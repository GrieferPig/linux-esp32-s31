// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple's GPU firmware: Rogue fixed-function hardware driven by Apple's GFX
 * firmware instead of Imagination's.
 *
 * This file is what the chips share: job submission through the firmware's
 * work rings, completion from its stamps and events, the order of geometry
 * and fragment jobs, the GPU's power and performance state (Fender), runtime
 * PM, sleep and recovery. The processor the firmware runs on, its memory
 * layout and its commands belong to the chip (struct pvr_apple_chip,
 * pvr_apple_chip.h): pvr_apple_t8010.c for the A10, pvr_apple_s8003.c for the
 * A9.
 */

#include "pvr_apple.h"
#include "pvr_apple_chip.h"
#include "pvr_apple_layout.h"
#include "pvr_context.h"
#include "pvr_device.h"
#include "pvr_drv.h"
#include "pvr_free_list.h"
#include "pvr_gem.h"
#include "pvr_hwrt.h"
#include "pvr_job.h"
#include "pvr_mmu.h"
#include "pvr_power.h"
#include "pvr_queue.h"
#include "pvr_rogue_cr_defs.h"
#include "pvr_rogue_heap_config.h"
#include "pvr_stream_defs.h"
#include "pvr_vm.h"

#include <drm/drm_print.h>
#include <drm/gpu_scheduler.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>

struct pvr_apple_fence {
	struct dma_fence base;
	struct list_head node;
	struct drm_gpu_scheduler *sched;
	ktime_t submitted;
	bool firmware_fault;
};

/*
 * How often the stamps are checked while jobs are pending. A jiffy-based
 * delay (1-2 ms per check) cost a render about 4 ms: a geometry and a
 * fragment wait each.
 */
static unsigned int pvr_apple_poll_us = 100;
module_param_named(apple_poll_us, pvr_apple_poll_us, uint, 0644);
MODULE_PARM_DESC(apple_poll_us, "Apple A10: microseconds between job completion checks (default 100)");

/*
 * With the firmware's interrupt taken, checks stay apple_poll_us apart for
 * this long after the firmware announced a completion: the stamps and ring
 * watermarks that make a job done are not all in memory at once.
 */
#define PVR_APPLE_FAST_US	1000

/*
 * Idle time before runtime PM powers the GPU off, unless the chip sets its
 * own (&pvr_apple_chip.autosuspend_ms); tunable in sysfs.
 */
#define PVR_APPLE_AUTOSUSPEND_MS	1000

static unsigned int pvr_apple_perf_state;
module_param_named(apple_perf_state, pvr_apple_perf_state, uint, 0444);
MODULE_PARM_DESC(apple_perf_state,
		 "Apple GPU performance state: 0 uses the chip default; "
		 "a nonzero value requests a fixed state");

static bool pvr_apple_devfreq_param;
module_param_named(apple_devfreq, pvr_apple_devfreq_param, bool, 0444);
MODULE_PARM_DESC(apple_devfreq,
		 "Apple GPU: scale the clock with devfreq on chips that run at a fixed state by default (A7) (default 0)");

static bool pvr_apple_fw_deps_param = true;
module_param_named(apple_fw_deps, pvr_apple_fw_deps_param, bool, 0644);
MODULE_PARM_DESC(apple_fw_deps,
		 "Apple A9: order a render job behind earlier render jobs in the firmware (stamp waits) instead of on the CPU; read when a job is armed (default 1)");

/* The chip runs at one state, unless apple_devfreq asks for scaling */
static bool pvr_apple_fixed_perf_state(struct pvr_apple *apple)
{
	return apple->chip->fixed_perf_state && !pvr_apple_devfreq_param;
}

static struct pvr_apple *to_apple(struct pvr_device *pvr_dev)
{
	return pvr_dev->apple;
}

static void pvr_apple_stat_show(struct seq_file *s, const char *name, const struct pvr_apple_stat *st)
{
	seq_printf(s, "%s last %llu max %llu avg %llu n %llu\n", name, st->last, st->max,
		   st->n ? div64_u64(st->sum, st->n) : 0, st->n);
}

/* Ask Fender for power state @state and wait until it reports it */
int pvr_apple_request_power_state(struct pvr_apple *apple, u32 state)
{
	u32 val;
	int err;

	writel(FENDER_POWER_REQUEST | state, apple->fender + FENDER_POWER_STATE);
	err = readl_poll_timeout(apple->fender + FENDER_POWER_STATE, val,
				 (val & FENDER_POWER_STATE_MASK) == state, 100, 100000);
	if (err)
		dev_err(apple_dev(apple), "Fender power state %u not reached (%#x)\n", state, val);
	else
		apple->perf_state = state;
	return err;
}

/**
 * pvr_apple_start_power_state() - The power state the core starts in
 * @apple: Apple firmware state.
 *
 * Return: the fixed state, the minimum state for devfreq, or the maximum
 * state as a fallback. State 0 is off.
 */
u32 pvr_apple_start_power_state(struct pvr_apple *apple)
{
	u32 state;

	if (pvr_apple_fixed_perf_state(apple))
		return apple->perf_state_max ?: 1;

	if (pvr_apple_perf_state)
		state = pvr_apple_perf_state;
	else if (IS_ENABLED(CONFIG_PM_DEVFREQ) && !apple->devfreq_failed &&
		 apple->perf_state_min)
		state = apple->perf_state_min;
	else
		state = apple->perf_state_max;
	return clamp(state, 1u, apple->perf_state_max ?: 1u);
}

/**
 * pvr_apple_fender_power_on() - Power the Rogue core up
 * @apple: Apple firmware state.
 *
 * For a chip's boot(), once its firmware runs far enough to serve Fender.
 *
 * Return: 0 or a negative error.
 */
int pvr_apple_fender_power_on(struct pvr_apple *apple)
{
	u32 state;
	int err;

	/* A core left on by a previous boot is reset through state 0 first. */
	state = readl(apple->fender + FENDER_POWER_STATE) & FENDER_POWER_STATE_MASK;
	if (state != 0) {
		err = pvr_apple_request_power_state(apple, 0);
		if (err)
			return err;
	}
	/*
	 * Powering up and changing the clock are the same request: start in
	 * the fixed state if one is set, else the fastest; devfreq takes it
	 * from there.
	 */
	mutex_lock(&apple->perf_lock);
	err = pvr_apple_request_power_state(apple, pvr_apple_start_power_state(apple));
	mutex_unlock(&apple->perf_lock);
	return err;
}

static void pvr_apple_poll_work(struct work_struct *work);
static void pvr_apple_check(struct pvr_apple *apple, bool from_irq);
static enum hrtimer_restart pvr_apple_poll_timer(struct hrtimer *timer);
static u32 pvr_apple_frag_retired(struct pvr_apple *apple);
static u32 pvr_apple_frag_retired_seq(struct pvr_apple *apple);

/*
 * GPU frequency scaling: devfreq picks an OPP from the time jobs were in
 * flight, and the OPP's level is the performance state to request. The
 * firmware is left out: its own DVFS is off (FENDER.md section 9).
 */
/* The platform device's driver data is the DRM device (pvr_probe()) */
static struct pvr_apple *pvr_apple_from_dev(struct device *dev)
{
	struct drm_device *drm_dev = dev_get_drvdata(dev);

	return to_apple(to_pvr_device(drm_dev));
}

static int pvr_apple_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct pvr_apple *apple = pvr_apple_from_dev(dev);
	struct dev_pm_opp *opp;
	u32 level;
	int err = 0;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	level = dev_pm_opp_get_level(opp);
	*freq = dev_pm_opp_get_freq(opp);
	dev_pm_opp_put(opp);

	mutex_lock(&apple->perf_lock);
	if (apple->booted && level != apple->perf_state) {
		dev_dbg(dev, "performance state %u -> %u\n", apple->perf_state, level);
		err = pvr_apple_request_power_state(apple, level);
	}
	mutex_unlock(&apple->perf_lock);
	return err;
}

static int pvr_apple_devfreq_status(struct device *dev, struct devfreq_dev_status *status)
{
	struct pvr_apple *apple = pvr_apple_from_dev(dev);
	ktime_t now = ktime_get();
	unsigned long flags;
	u64 busy;

	spin_lock_irqsave(&apple->fence_lock, flags);
	busy = apple->busy_ns;
	if (apple->busy_since) {
		u64 ns = ktime_to_ns(ktime_sub(now, apple->busy_since));

		busy += ns;
		apple->busy_total_ns += ns;
		apple->busy_since = now;
	}
	apple->busy_ns = 0;
	spin_unlock_irqrestore(&apple->fence_lock, flags);

	status->busy_time = busy;
	status->total_time = ktime_to_ns(ktime_sub(now, apple->stat_since));
	apple->stat_since = now;
	status->current_frequency = apple->devfreq ? apple->devfreq->previous_freq : 0;
	return 0;
}

/*
 * Default simple_ondemand tuning: a compositor frame must finish well inside
 * its 16.7 ms, so ramp early (above 40% busy) rather than near saturation.
 * Userspace power profiles can adjust upthreshold/downdifferential via sysfs.
 */
#define PVR_APPLE_DEVFREQ_UPTHRESHOLD		40
#define PVR_APPLE_DEVFREQ_DOWNDIFFERENTIAL	10

/*
 * Read the OPP bounds for scaling chips. On fixed-state chips, accept an
 * opt-in state only if it is within the chip limit and has a matching OPP.
 */
static void pvr_apple_opp_init(struct pvr_apple *apple)
{
	struct device *dev = apple_dev(apple);
	unsigned long min_freq = 0, freq = ULONG_MAX;
	struct dev_pm_opp *opp;
	int err;

	apple->perf_state_max = apple->chip->perf_state_max;
	err = devm_pm_opp_of_add_table(dev);
	if (pvr_apple_fixed_perf_state(apple)) {
		u32 level = pvr_apple_perf_state ?: apple->chip->fixed_perf_state_limit;

		if (!level || level == apple->perf_state_max)
			return;
		if (level > apple->chip->fixed_perf_state_limit) {
			dev_warn(dev,
				 "fixed GPU state %u outside override range; retaining state %u\n",
				 level, apple->perf_state_max);
			return;
		}
		opp = err ? ERR_PTR(err) : dev_pm_opp_find_level_exact(dev, level);
		if (IS_ERR(opp)) {
			dev_warn(dev,
				 "fixed GPU state %u unavailable (%pe); retaining state %u\n",
				 level, opp, apple->perf_state_max);
			return;
		}
		dev_pm_opp_put(opp);
		apple->perf_state_max = level;
		dev_info(dev, "fixed GPU start state %u from the OPP table\n", level);
		return;
	}
	if (err || dev_pm_opp_get_opp_count(dev) <= 0)
		return;
	opp = dev_pm_opp_find_freq_ceil(dev, &min_freq);
	if (!IS_ERR(opp)) {
		apple->perf_state_min = dev_pm_opp_get_level(opp);
		dev_pm_opp_put(opp);
	}
	opp = dev_pm_opp_find_freq_floor(dev, &freq);
	if (IS_ERR(opp))
		return;
	apple->perf_state_max = dev_pm_opp_get_level(opp);
	dev_pm_opp_put(opp);
	dev_dbg(dev, "OPP table: %d states, %lu..%lu Hz (states %u..%u)\n",
		dev_pm_opp_get_opp_count(dev), min_freq, freq,
		apple->perf_state_min, apple->perf_state_max);
}

static void pvr_apple_cooling_unregister(void *cdev)
{
	devfreq_cooling_unregister(cdev);
}

static void pvr_apple_devfreq_fallback_max(struct pvr_apple *apple)
{
	mutex_lock(&apple->perf_lock);
	apple->devfreq_failed = true;
	if (apple->booted && apple->perf_state != apple->perf_state_max)
		pvr_apple_request_power_state(apple, apple->perf_state_max);
	mutex_unlock(&apple->perf_lock);
}

/* Scale the clock once the firmware runs: no state changes while it starts */
static void pvr_apple_devfreq_start(struct pvr_apple *apple)
{
	static struct devfreq_dev_profile profile = {
		.polling_ms = 20,
		.target = pvr_apple_devfreq_target,
		.get_dev_status = pvr_apple_devfreq_status,
	};
	struct device *dev = apple_dev(apple);
	unsigned long freq = 0;
	struct dev_pm_opp *opp;

	if (apple->devfreq || pvr_apple_fixed_perf_state(apple) || pvr_apple_perf_state ||
	    dev_pm_opp_get_opp_count(dev) <= 0)
		return;
	opp = dev_pm_opp_find_freq_ceil(dev, &freq);
	if (IS_ERR(opp)) {
		pvr_apple_devfreq_fallback_max(apple);
		return;
	}
	dev_pm_opp_put(opp);

	profile.initial_freq = freq;
	apple->ondemand_data.upthreshold = PVR_APPLE_DEVFREQ_UPTHRESHOLD;
	apple->ondemand_data.downdifferential = PVR_APPLE_DEVFREQ_DOWNDIFFERENTIAL;
	apple->stat_since = ktime_get();
	apple->devfreq = devm_devfreq_add_device(dev, &profile, DEVFREQ_GOV_SIMPLE_ONDEMAND,
						 &apple->ondemand_data);
	if (IS_ERR(apple->devfreq)) {
		dev_warn(dev, "no GPU frequency scaling: %pe\n", apple->devfreq);
		apple->devfreq = NULL;
		pvr_apple_devfreq_fallback_max(apple);
		return;
	}

	/*
	 * A thermal zone can cap the clock (cooling-maps naming the GPU). A
	 * phone has no fan: without this, the fastest state heats the SoC to
	 * its critical trip within minutes (iPhone 6s: 50 to 93 C in ~2 min).
	 */
	if (of_property_present(dev->of_node, "#cooling-cells")) {
		struct thermal_cooling_device *cdev;

		cdev = of_devfreq_cooling_register(dev->of_node, apple->devfreq);
		if (IS_ERR(cdev))
			dev_warn(dev, "GPU is not a cooling device: %pe\n", cdev);
		else
			devm_add_action_or_reset(dev, pvr_apple_cooling_unregister, cdev);
	}
}

/* devm action: a booted firmware is stopped when the device goes (probe failure) */
static void pvr_apple_stop_firmware(void *data)
{
	struct pvr_apple *apple = data;

	if (!apple->booted)
		return;
	apple->chip->stop(apple, false);
	cancel_delayed_work_sync(&apple->poll_work);
	hrtimer_cancel(&apple->poll_timer);
	apple->booted = false;
	WRITE_ONCE(apple->fw_events_active, false);
}

/**
 * pvr_apple_fw_load() - Load the chip's firmware file
 * @apple: Apple firmware state.
 * @max_size: Largest image the chip takes.
 *
 * For a chip's init(). The image stays in &pvr_apple.fw_image for as long as
 * the device, for every later start of the firmware.
 *
 * Return: 0 or a negative error.
 */
int pvr_apple_fw_load(struct pvr_apple *apple, size_t max_size)
{
	struct device *dev = apple_dev(apple);
	const char *name = apple->chip->fw_name;
	const struct firmware *fw;
	int err;

	of_property_read_string(dev->of_node, "firmware-name", &name);
	err = request_firmware(&fw, name, dev);
	if (err)
		return dev_err_probe(dev, err, "cannot load %s\n", name);
	if (fw->size > max_size) {
		release_firmware(fw);
		return dev_err_probe(dev, -EINVAL, "%s too large\n", name);
	}
	apple->fw_image = devm_kmemdup(dev, fw->data, fw->size, GFP_KERNEL);
	apple->fw_size = fw->size;
	release_firmware(fw);
	if (!apple->fw_image)
		return -ENOMEM;
	return 0;
}

/* Track our one suspend reference, including jobless resumes and failed starts.
 * devfreq changes its suspend count even when its governor callback fails.
 * Do not take submit_lock here: devfreq callbacks have their own lock order.
 */
static void pvr_apple_devfreq_suspend(struct pvr_apple *apple)
{
	mutex_lock(&apple->devfreq_lock);
	if (apple->devfreq && !apple->devfreq_suspended) {
		devfreq_suspend_device(apple->devfreq);
		WRITE_ONCE(apple->devfreq_suspended, true);
	}
	mutex_unlock(&apple->devfreq_lock);
}

static void pvr_apple_devfreq_resume(struct pvr_apple *apple)
{
	mutex_lock(&apple->devfreq_lock);
	if (apple->devfreq && apple->devfreq_suspended) {
		devfreq_resume_device(apple->devfreq);
		WRITE_ONCE(apple->devfreq_suspended, false);
	}
	mutex_unlock(&apple->devfreq_lock);
}

static int pvr_apple_power_init(struct pvr_device *pvr_dev)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;
	struct platform_device *pdev = to_platform_device(dev);
	struct pvr_apple *apple;
	unsigned int i;
	int err;

	apple = devm_kzalloc(dev, sizeof(*apple), GFP_KERNEL);
	if (!apple)
		return -ENOMEM;
	apple->pvr_dev = pvr_dev;
	apple->chip = pvr_dev->device_data->apple_chip;
	pvr_dev->apple = apple;
	err = devm_mutex_init(dev, &apple->submit_lock);
	if (!err)
		err = devm_mutex_init(dev, &apple->wb_lock);
	if (!err)
		err = devm_mutex_init(dev, &apple->perf_lock);
	if (!err)
		err = devm_mutex_init(dev, &apple->devfreq_lock);
	if (!err)
		err = devm_mutex_init(dev, &apple->pm_lock);
	if (err)
		return err;
	atomic_set(&apple->fault_pending, 0);
	spin_lock_init(&apple->fence_lock);
	spin_lock_init(&apple->event_lock);
	init_waitqueue_head(&apple->geom_done_wq);
	for (i = 0; i < APPLE_ENGINES; i++)
		INIT_LIST_HEAD(&apple->pending[i]);
	INIT_DELAYED_WORK(&apple->poll_work, pvr_apple_poll_work);
	hrtimer_setup(&apple->poll_timer, pvr_apple_poll_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	apple->fence_context = dma_fence_context_alloc(APPLE_ENGINES);

	apple->fender = devm_platform_ioremap_resource_byname(pdev, "fender");
	if (IS_ERR(apple->fender))
		return PTR_ERR(apple->fender);

	/*
	 * Before init, which may read the chip's rows from it, and before
	 * powering on: power_on() requests the fastest state.
	 */
	pvr_apple_opp_init(apple);

	err = apple->chip->init(apple);
	if (err)
		return err;

	/*
	 * Reading the GPU ID powers the GPU on, which boots the firmware: a probe
	 * failing after that (the support check without exp_hw_support) left it
	 * running, and the next probe could not boot it (-ETIME) until a reboot.
	 * Stop it on the way out, as pvr_apple_fini() does for a bound device.
	 */
	err = devm_add_action(dev, pvr_apple_stop_firmware, apple);
	if (err)
		return err;

	/*
	 * Each runtime resume boots the firmware again: idle for longer than
	 * a frame or two before powering it off.
	 */
	pm_runtime_set_autosuspend_delay(dev, apple->chip->autosuspend_ms ?:
					      PVR_APPLE_AUTOSUSPEND_MS);

	return 0;
}

static int pvr_apple_boot(struct pvr_apple *apple)
{
	int err;

	if (apple->booted)
		return 0;
	err = apple->chip->boot(apple);
	if (!err)
		apple->booted = true;
	return err;
}

static int pvr_apple_fw_restart(struct pvr_apple *apple);
static void pvr_apple_fw_stop(struct pvr_apple *apple);

/*
 * Runtime PM. Every job the firmware runs holds a runtime-PM reference from
 * pvr_apple_run_job() until its fence leaves the pending list, so the GPU
 * goes idle only with nothing in flight. Then the firmware is shut down and
 * the GPU powered off; the next job boots it again with fresh init data, as
 * after a reset. At probe, before the init data exists, power on only boots
 * the firmware: pvr_apple_fw_init() follows.
 */
static int pvr_apple_power_on(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	ktime_t start = ktime_get();

	if (apple->chip->gate_off_ms && apple->gate_off) {
		s64 remaining = (s64)apple->chip->gate_off_ms * USEC_PER_MSEC -
				ktime_us_delta(start, apple->gate_off);

		if (remaining > 0)
			msleep(DIV_ROUND_UP(remaining, USEC_PER_MSEC));
	}
	/* The driver core resumes a device before .remove(). Powering the
	 * domain must not boot an idle firmware just to tear it down again.
	 * The first job after resume starts it in pvr_apple_prepare_job().
	 */
	if (READ_ONCE(apple->stopping))
		return -ENODEV;
	return apple->fw_ready ? 0 : pvr_apple_boot(apple);
}

int pvr_apple_prepare_job(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	ktime_t start = 0;
	int err;

	mutex_lock(&apple->submit_lock);
	if (!READ_ONCE(apple->stopping) && !apple->booted)
		start = ktime_get();
	err = READ_ONCE(apple->stopping) ? -ENODEV :
		apple->booted ? 0 : pvr_apple_fw_restart(apple);
	mutex_unlock(&apple->submit_lock);
	if (start) {
		spin_lock_irq(&apple->fence_lock);
		pvr_apple_stat_add(&apple->boot_us, ktime_us_delta(ktime_get(), start));
		spin_unlock_irq(&apple->fence_lock);
	}
	if (err)
		dev_err(apple_dev(apple), "GPU did not start: %d\n", err);
	else if (READ_ONCE(apple->devfreq_suspended))
		pvr_apple_devfreq_resume(apple);
	return err;
}

static int pvr_apple_power_off(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	int err;

	/* Terminal shutdown already stopped firmware; never wait on submitters. */
	if (READ_ONCE(apple->stopping))
		return 0;
	if (!apple->fw_ready)
		return 0;

	pvr_apple_devfreq_suspend(apple);
	mutex_lock(&apple->submit_lock);
	/*
	 * Nothing holds a job reference, so this does not wait in practice.
	 * A firmware that a reset stopped has nothing to wait for.
	 */
	err = apple->booted ? pvr_apple_wait_idle(apple, 1000000) : 0;
	if (!err) {
		pvr_apple_fw_stop(apple);
		apple->chip->idle(apple);
	}
	mutex_unlock(&apple->submit_lock);
	if (err) {
		pvr_apple_devfreq_resume(apple);
		return -EBUSY;
	}
	/* the pollers run only while fences are pending; none are */
	hrtimer_cancel(&apple->poll_timer);
	cancel_delayed_work_sync(&apple->poll_work);
	if (apple->chip->gate_off_ms)
		apple->gate_off = ktime_get();
	return 0;
}

const struct pvr_power_sequence_ops pvr_power_sequence_ops_apple = {
	.init = pvr_apple_power_init,
	.power_on = pvr_apple_power_on,
	.power_off = pvr_apple_power_off,
};

static void wr32(u8 *base, u32 offset, u32 value)
{
	*(__le32 *)(base + offset) = cpu_to_le32(value);
}

static int pvr_apple_gpu_buf_init_vm(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx,
				     struct pvr_apple_gpu_page *page, u64 device_addr, size_t size)
{
	struct pvr_device *pvr_dev = apple->pvr_dev;
	int err;

	page->obj = pvr_gem_object_create(pvr_dev, size, PVR_BO_FW_FLAGS_DEVICE_UNCACHED);
	if (IS_ERR(page->obj))
		return PTR_ERR(page->obj);
	page->map = pvr_gem_object_vmap(page->obj);
	if (IS_ERR(page->map)) {
		err = PTR_ERR(page->map);
		goto err_put;
	}
	memset(page->map, 0, size);
	err = pvr_vm_map(vm_ctx, page->obj, 0, device_addr, size);
	if (err)
		goto err_vunmap;
	page->device_addr = device_addr;
	page->size = size;
	return 0;

err_vunmap:
	pvr_gem_object_vunmap(page->obj);
err_put:
	pvr_gem_object_put(page->obj);
	page->obj = NULL;
	return err;
}

static int pvr_apple_gpu_page_init_vm(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx,
				      struct pvr_apple_gpu_page *page, u64 device_addr)
{
	return pvr_apple_gpu_buf_init_vm(apple, vm_ctx, page, device_addr, PVR_DEVICE_PAGE_SIZE);
}

static int pvr_apple_gpu_page_init(struct pvr_apple *apple, struct pvr_apple_gpu_page *page,
				   u64 device_addr)
{
	return pvr_apple_gpu_page_init_vm(apple, apple->pvr_dev->kernel_vm_ctx, page, device_addr);
}

static void pvr_apple_gpu_page_fini_vm(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx,
				       struct pvr_apple_gpu_page *page)
{
	if (!page->obj)
		return;
	pvr_vm_unmap_obj(vm_ctx, page->obj, page->device_addr, page->size);
	pvr_gem_object_vunmap(page->obj);
	pvr_gem_object_put(page->obj);
	page->obj = NULL;
}

static void pvr_apple_gpu_page_fini(struct pvr_apple *apple, struct pvr_apple_gpu_page *page)
{
	pvr_apple_gpu_page_fini_vm(apple, apple->pvr_dev->kernel_vm_ctx, page);
}

static void pvr_apple_gpu_pages_fini(struct pvr_apple *apple)
{
	if (apple->zero_obj) {
		pvr_gem_object_put(apple->zero_obj);
		apple->zero_obj = NULL;
	}
	pvr_apple_gpu_page_fini(apple, &apple->usc);
	pvr_apple_gpu_page_fini(apple, &apple->pds);
	pvr_apple_gpu_page_fini(apple, &apple->data);
}

/*
 * The data buffer holds the terminate-only stream at +0 and the PDS HALT at
 * +0x1000: two 4 KiB pages, one page of a 16 KiB kernel.
 */
#define PVR_APPLE_GPU_DATA_SIZE	max_t(size_t, PVR_DEVICE_PAGE_SIZE, SZ_8K)

static int pvr_apple_gpu_pages_init(struct pvr_apple *apple)
{
	int err;

	err = pvr_apple_gpu_buf_init_vm(apple, apple->pvr_dev->kernel_vm_ctx, &apple->data,
					PVR_APPLE_GPU_DATA, PVR_APPLE_GPU_DATA_SIZE);
	if (!err)
		err = pvr_apple_gpu_page_init(apple, &apple->pds, APPLE_GPU_PDS);
	if (!err)
		err = pvr_apple_gpu_page_init(apple, &apple->usc, APPLE_GPU_USC);
	if (!err) {
		apple->zero_obj = pvr_gem_object_create(apple->pvr_dev, PVR_DEVICE_PAGE_SIZE,
							PVR_BO_FW_FLAGS_DEVICE_UNCACHED);
		if (IS_ERR(apple->zero_obj)) {
			err = PTR_ERR(apple->zero_obj);
			apple->zero_obj = NULL;
		}
	}
	if (err) {
		pvr_apple_gpu_pages_fini(apple);
		return err;
	}

	/* Terminate-only stream; HALT for the terminate and context PDS programs */
	wr32(apple->data.map, 0x0000, 0x80000000);
	wr32(apple->data.map, 0x1000, 0xd3000000);
	wr32(apple->pds.map, 0x0000, 0xd3000000);
	return 0;
}

static void pvr_apple_write_out(struct pvr_apple *apple, enum pvr_apple_engine engine);

static void pvr_apple_switch_vm(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx)
{
	struct pvr_device *pvr_dev = apple->pvr_dev;
	dma_addr_t root = pvr_vm_get_page_table_root_addr(vm_ctx);
	__le32 *gen;

	lockdep_assert_held(&apple->submit_lock);
	if (root == apple->vm_root)
		return;
	if (apple->chip->write_out) {
		pvr_apple_write_out(apple, APPLE_ENGINE_FRAG);
		pvr_apple_write_out(apple, APPLE_ENGINE_COMPUTE);
	}
	if (apple->chip->switch_vm) {
		apple->chip->switch_vm(apple, root);
	} else {
		*(__le64 *)(apple->heap + apple->layout.mmu_root) = cpu_to_le64(root);
		pvr_cr_write32(pvr_dev, ROGUE_CR_MMU_CBASE_MAPPING_CONTEXT, 0);
		pvr_cr_write32(pvr_dev, ROGUE_CR_MMU_CBASE_MAPPING, (u32)(root >> 12));
	}
	gen = (__le32 *)(apple->heap + apple->layout.mmu_gen);
	*gen = cpu_to_le32(le32_to_cpu(*gen) + 0x400000);	/* full invalidation */
	wmb();
	apple->vm_root = root;
}

static u32 pvr_apple_completed_seq(struct pvr_apple *apple)
{
	return heap_read32(apple, apple->layout.stamp[APPLE_ENGINE_COMPUTE]);
}

static int pvr_apple_wait(struct pvr_apple *apple, u32 seq, unsigned int timeout_us)
{
	u32 done;
	int err;

	err = read_poll_timeout(pvr_apple_completed_seq, done,
				(s32)(done - seq) >= 0 || READ_ONCE(apple->fault), 1000,
				timeout_us, false, apple);
	return !err && (s32)(done - seq) < 0 ? -EIO : err;
}

static u32 pvr_apple_engine_done(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	if (apple->chip->engine_done)
		return apple->chip->engine_done(apple, engine);
	return heap_read32(apple, apple->layout.stamp[engine]);
}

/* For a wait: what the firmware posted meanwhile is read first */
static u32 pvr_apple_engine_poll(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	if (!READ_ONCE(apple->stopping) && apple->chip->events)
		apple->chip->events(apple);
	return pvr_apple_engine_done(apple, engine);
}

static u32 pvr_apple_engine_last(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	switch (engine) {
	case APPLE_ENGINE_GEOM:
		return apple->ta_seq;
	case APPLE_ENGINE_FRAG:
		return apple->frag_seq;
	default:
		return apple->last_seq;
	}
}

static int pvr_apple_jobs_show(struct seq_file *s, void *unused)
{
	struct pvr_apple *apple = s->private;
	struct device *dev = apple_dev(apple);
	static const char *const names[APPLE_ENGINES] = {
		[APPLE_ENGINE_GEOM] = "geometry",
		[APPLE_ENGINE_FRAG] = "fragment",
		[APPLE_ENGINE_COMPUTE] = "compute",
	};
	u32 submitted[APPLE_ENGINES], done[APPLE_ENGINES];
	unsigned int pending[APPLE_ENGINES] = {};
	struct pvr_apple_fence *fence;
	u64 retired_total, busy_ns, busy_total_ns;
	u64 job_last[APPLE_ENGINES], job_max[APPLE_ENGINES], job_sum[APPLE_ENGINES], job_n[APPLE_ENGINES];
	struct pvr_apple_stat wait_us[APPLE_ENGINES], run_us[APPLE_ENGINES], irq_us;
	struct pvr_apple_stat irq_to_signal_us, geom_to_frag_us, boot_us, prepare_us;
	struct pvr_apple_stat ioctl_us[APPLE_IOCTLS];
	u64 retired_after_irq, retired_by_poll, irq_empty, retired_after_irq_recheck;
	struct pvr_apple_stat irq_to_check_us, irq_recheck_to_signal_us;
	static const char *const ioctl_names[APPLE_IOCTLS] = {
		[APPLE_IOCTL_CREATE_BO] = "ioctl CREATE_BO us",
		[APPLE_IOCTL_VM_MAP] = "ioctl VM_MAP us",
		[APPLE_IOCTL_CREATE_VM_CONTEXT] = "ioctl CREATE_VM_CONTEXT us",
		[APPLE_IOCTL_CREATE_CONTEXT] = "ioctl CREATE_CONTEXT us",
		[APPLE_IOCTL_CREATE_FREE_LIST] = "ioctl CREATE_FREE_LIST us",
		[APPLE_IOCTL_CREATE_HWRT_DATASET] = "ioctl CREATE_HWRT_DATASET us",
		[APPLE_IOCTL_SUBMIT_JOBS] = "ioctl SUBMIT_JOBS us",
	};
	struct pvr_device *pvr_dev = apple->pvr_dev;
	unsigned long jobs = 0, id;
	struct pvr_job *job;
	bool irq_on;
	unsigned long flags;
	bool booted, fault = false;
	const char *runtime_status;
	int engine;

	mutex_lock(&apple->submit_lock);
	booted = apple->booted;
	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		submitted[engine] = pvr_apple_engine_last(apple, engine);
		done[engine] = pvr_apple_engine_done(apple, engine);
	}
	fault = READ_ONCE(apple->fault);
	spin_lock_irqsave(&apple->fence_lock, flags);
	for (engine = 0; engine < APPLE_ENGINES; engine++)
		list_for_each_entry(fence, &apple->pending[engine], node)
			pending[engine]++;
	retired_total = apple->retired_total;
	busy_ns = apple->busy_ns;
	busy_total_ns = apple->busy_total_ns;
	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		job_last[engine] = apple->job_us_last[engine];
		job_max[engine] = apple->job_us_max[engine];
		job_sum[engine] = apple->job_us_sum[engine];
		job_n[engine] = apple->job_us_n[engine];
	}
	memcpy(wait_us, apple->wait_us, sizeof(wait_us));
	memcpy(run_us, apple->run_us, sizeof(run_us));
	irq_us = apple->irq_us;
	irq_to_signal_us = apple->irq_to_signal_us;
	retired_after_irq = apple->retired_after_irq;
	retired_by_poll = apple->retired_by_poll;
	irq_empty = apple->irq_empty;
	retired_after_irq_recheck = apple->retired_after_irq_recheck;
	irq_recheck_to_signal_us = apple->irq_recheck_to_signal_us;
	irq_to_check_us = apple->irq_to_check_us;
	geom_to_frag_us = apple->geom_to_frag_us;
	boot_us = apple->boot_us;
	prepare_us = apple->prepare_us;
	memcpy(ioctl_us, apple->ioctl_us, sizeof(ioctl_us));
	irq_on = apple->fw_irq_on;
	spin_unlock_irqrestore(&apple->fence_lock, flags);
	mutex_unlock(&apple->submit_lock);

	switch (READ_ONCE(dev->power.runtime_status)) {
	case RPM_ACTIVE:
		runtime_status = "active";
		break;
	case RPM_RESUMING:
		runtime_status = "resuming";
		break;
	case RPM_SUSPENDED:
		runtime_status = "suspended";
		break;
	default:
		runtime_status = "suspending";
		break;
	}
	seq_printf(s, "booted %u\n", booted);
	for (engine = 0; engine < APPLE_ENGINES; engine++)
		seq_printf(s, "%s submitted %u done %u pending %u\n", names[engine],
			   submitted[engine], done[engine], pending[engine]);
	for (engine = 0; engine < APPLE_ENGINES; engine++)
		seq_printf(s, "%s job_us last %llu max %llu avg %llu n %llu sum %llu\n", names[engine],
			   job_last[engine], job_max[engine],
			   job_n[engine] ? div64_u64(job_sum[engine], job_n[engine]) : 0, job_n[engine],
			   job_sum[engine]);
	seq_printf(s, "retired_total %llu\nbusy_ns %llu\nbusy_total_ns %llu\n", retired_total, busy_ns,
		   busy_total_ns);
	seq_printf(s, "fault %u\n", fault);
	seq_printf(s, "runtime_pm_status %s\n", runtime_status);
	seq_printf(s, "fw_irq %s\n",
		   apple->fw_irq ? (irq_on ? "on" : "off") :
		   READ_ONCE(apple->fw_events_active) ? "rtkit" : "none");

	/* Where a job's time goes, in us; statistics only */
	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		char name[32];

		snprintf(name, sizeof(name), "%s wait_us", names[engine]);
		pvr_apple_stat_show(s, name, &wait_us[engine]);
		snprintf(name, sizeof(name), "%s run_us", names[engine]);
		pvr_apple_stat_show(s, name, &run_us[engine]);
	}
	pvr_apple_stat_show(s, "kick_to_irq_us", &irq_us);
	pvr_apple_stat_show(s, "irq_to_signal_us", &irq_to_signal_us);
	pvr_apple_stat_show(s, "geometry_signal_to_fragment_run_us", &geom_to_frag_us);
	pvr_apple_stat_show(s, "firmware_start_us", &boot_us);
	pvr_apple_stat_show(s, "chip_prepare_us", &prepare_us);
	for (engine = 0; engine < APPLE_IOCTLS; engine++)
		pvr_apple_stat_show(s, ioctl_names[engine], &ioctl_us[engine]);
	seq_printf(s, "irqs %lld\npolls %lld\n", (long long)atomic64_read(&apple->irqs),
		   (long long)atomic64_read(&apple->polls));
	seq_printf(s, "retired after_irq %llu after_irq_recheck %llu by_poll %llu; interrupts that found nothing %llu\n",
		   retired_after_irq, retired_after_irq_recheck, retired_by_poll, irq_empty);
	pvr_apple_stat_show(s, "irq_recheck_to_signal_us", &irq_recheck_to_signal_us);
	pvr_apple_stat_show(s, "irq_to_check_us", &irq_to_check_us);

	/* What is alive now, for leak checks */
	xa_for_each(&pvr_dev->job_ids, id, job)
		jobs++;
	/* vm_ctxs includes the driver's own: the kernel VM, and a chip's (the A8's park VM) */
	seq_printf(s, "live jobs %lu vm_ctxs %d (driver's included) gem_objs %d gem_bytes %lld mmu_pages %d\n",
		   jobs, atomic_read(&pvr_dev->live.vm_ctxs),
		   atomic_read(&pvr_dev->live.gem_objs),
		   (long long)atomic64_read(&pvr_dev->live.gem_bytes),
		   atomic_read(&pvr_dev->live.mmu_pages));
	if (apple->chip->debugfs_show)
		apple->chip->debugfs_show(apple, s);

	return 0;
}
static int pvr_apple_jobs_open(struct inode *inode, struct file *file)
{
	return single_open(file, pvr_apple_jobs_show, inode->i_private);
}

/* Any write zeroes the statistics (not the counts of what is alive) */
static ssize_t pvr_apple_jobs_write(struct file *file, const char __user *buf, size_t len,
				    loff_t *ppos)
{
	struct pvr_apple *apple = ((struct seq_file *)file->private_data)->private;
	int engine;

	spin_lock_irq(&apple->fence_lock);
	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		apple->job_us_last[engine] = 0;
		apple->job_us_max[engine] = 0;
		apple->job_us_sum[engine] = 0;
		apple->job_us_n[engine] = 0;
	}
	memset(apple->wait_us, 0, sizeof(apple->wait_us));
	memset(apple->run_us, 0, sizeof(apple->run_us));
	memset(&apple->irq_us, 0, sizeof(apple->irq_us));
	memset(&apple->irq_to_signal_us, 0, sizeof(apple->irq_to_signal_us));
	memset(&apple->geom_to_frag_us, 0, sizeof(apple->geom_to_frag_us));
	memset(&apple->boot_us, 0, sizeof(apple->boot_us));
	memset(&apple->prepare_us, 0, sizeof(apple->prepare_us));
	memset(apple->ioctl_us, 0, sizeof(apple->ioctl_us));
	apple->retired_after_irq = 0;
	apple->retired_by_poll = 0;
	apple->irq_empty = 0;
	apple->retired_after_irq_recheck = 0;
	memset(&apple->irq_to_check_us, 0, sizeof(apple->irq_to_check_us));
	memset(&apple->irq_recheck_to_signal_us, 0, sizeof(apple->irq_recheck_to_signal_us));
	if (apple->chip->debugfs_reset)
		apple->chip->debugfs_reset(apple);
	atomic64_set(&apple->irqs, 0);
	atomic64_set(&apple->polls, 0);
	spin_unlock_irq(&apple->fence_lock);
	return len;
}

static const struct file_operations pvr_apple_jobs_fops = {
	.owner = THIS_MODULE,
	.open = pvr_apple_jobs_open,
	.read = seq_read,
	.write = pvr_apple_jobs_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/*
 * debugfs apple_start: a write starts the firmware if it is not running, as
 * the first job after a runtime suspend does, and lets the GPU idle (and
 * autosuspend) again: a firmware start and power cycle without a job.
 */
static ssize_t pvr_apple_start_write(struct file *file, const char __user *buf, size_t len,
				     loff_t *ppos)
{
	struct pvr_apple *apple = file->private_data;
	struct device *dev = apple_dev(apple);
	int err;

	err = pm_runtime_resume_and_get(dev);
	if (err)
		return err;
	mutex_lock(&apple->submit_lock);
	err = READ_ONCE(apple->stopping) ? -ENODEV :
	      apple->booted ? 0 : pvr_apple_fw_restart(apple);
	mutex_unlock(&apple->submit_lock);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	if (err)
		dev_err(dev, "apple_start: the firmware did not start: %d\n", err);
	return err ? err : len;
}

static const struct file_operations pvr_apple_start_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = pvr_apple_start_write,
	.llseek = noop_llseek,
};

void pvr_apple_debugfs_init(struct pvr_device *pvr_dev, struct dentry *root)
{
	if (!pvr_dev->apple)
		return;
	debugfs_create_file("apple_jobs", 0600, root, pvr_dev->apple, &pvr_apple_jobs_fops);
	debugfs_create_file("apple_start", 0200, root, pvr_dev->apple, &pvr_apple_start_fops);
}

static int pvr_apple_wait_engine(struct pvr_apple *apple, enum pvr_apple_engine engine, u32 seq,
				 unsigned int timeout_us)
{
	u32 done;

	/*
	 * 20 us steps: this runs before every render job is written and, at a
	 * switch of GPU VM, for every engine; 1 ms steps cost a scene-heavy
	 * WebGL page several milliseconds per frame
	 */
	int err;

	err = read_poll_timeout(pvr_apple_engine_poll, done,
				(s32)(done - seq) >= 0 || READ_ONCE(apple->fault), 20,
				timeout_us, false, apple, engine);
	return !err && (s32)(done - seq) < 0 ? -EIO : err;
}

/*
 * pvr_apple_wait_idle() for a chip with &pvr_apple_chip.wait_deadline: one
 * deadline for all engines, so a closing client or a VM that goes waits at
 * most @timeout_us under submit_lock, not one timeout per engine. A wait
 * that gives up names the engine, from memory only: the driver's counts
 * and the stamps the firmware wrote. No Fender, PMGR or Rogue register is
 * read, as after every job.
 */
static int pvr_apple_wait_idle_deadline(struct pvr_apple *apple, unsigned int timeout_us)
{
	static const char *const names[APPLE_ENGINES] = {
		[APPLE_ENGINE_GEOM] = "geometry",
		[APPLE_ENGINE_FRAG] = "fragment",
		[APPLE_ENGINE_COMPUTE] = "compute",
	};
	ktime_t deadline = ktime_add_us(ktime_get(), timeout_us);
	int engine, err = 0;

	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		s64 left = ktime_us_delta(deadline, ktime_get());

		/* Never 0: read_poll_timeout() takes 0 as no timeout at all */
		err = pvr_apple_wait_engine(apple, engine, pvr_apple_engine_last(apple, engine),
					    max_t(s64, min_t(s64, left, timeout_us), 1));
		if (err)
			break;
	}
	if (err)
		dev_err_ratelimited(apple_dev(apple),
				    "GPU not idle within %u us: %s submitted %u done %u%s (%d)\n",
				    timeout_us, names[engine], pvr_apple_engine_last(apple, engine),
				    pvr_apple_engine_done(apple, engine),
				    READ_ONCE(apple->fault) ? ", firmware fault" : "", err);
	return err;
}

/* Wait until every engine retired its submitted jobs; submit_lock held */
int pvr_apple_wait_idle(struct pvr_apple *apple, unsigned int timeout_us)
{
	int engine, err = 0;

	lockdep_assert_held(&apple->submit_lock);
	if (apple->chip->wait_deadline)
		return pvr_apple_wait_idle_deadline(apple, timeout_us);
	for (engine = 0; engine < APPLE_ENGINES && !err; engine++)
		err = pvr_apple_wait_engine(apple, engine, pvr_apple_engine_last(apple, engine),
					    timeout_us);
	return err;
}

/*
 * Queue a compute job: CDM control stream at @stream, context-state buffer at
 * @ctx_state (GPU virtual addresses in @vm_ctx). Returns its sequence number,
 * which the firmware writes to the completion stamp when the job retires, or
 * a negative error. May sleep: for a free job slot, and before switching GPU
 * context 0 to another VM until that VM's jobs have retired.
 */
/*
 * Sequence number of the last job on @engine whose GPU execution and firmware
 * retirement have both completed, ready for host write-out and fence signal.
 */
static u32 pvr_apple_engine_wb_done(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	u32 done = pvr_apple_engine_done(apple, engine);

	if (engine == APPLE_ENGINE_FRAG && !apple->chip->engine_done) {
		u32 retired = pvr_apple_frag_retired_seq(apple);

		if ((s32)(retired - done) < 0)
			done = retired;
	}
	return done;
}

/*
 * &pvr_apple_chip.write_out for the jobs on @engine completed so far, once
 * each: from the completion check before their fences signal, and before
 * the next job starts.
 */
static void pvr_apple_write_out(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	u32 done;
	int err;

	mutex_lock(&apple->wb_lock);
	done = pvr_apple_engine_wb_done(apple, engine);
	if ((s32)(done - apple->wb_seq[engine]) > 0) {
		err = apple->chip->write_out(apple);
		if (err)
			dev_warn_ratelimited(apple_dev(apple),
					     "write-out after %s job %u failed: %d\n",
					     engine == APPLE_ENGINE_FRAG ? "fragment" : "compute",
					     done, err);
		WRITE_ONCE(apple->wb_seq[engine], done);
	}
	mutex_unlock(&apple->wb_lock);
}

static int pvr_apple_submit_compute(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx,
				    u64 stream, u64 ctx_state)
{
	u32 seq;
	int err;

	mutex_lock(&apple->submit_lock);
	while (apple->geom_pending && !READ_ONCE(apple->fault)) {
		mutex_unlock(&apple->submit_lock);
		if (!wait_event_timeout(apple->geom_done_wq,
					!READ_ONCE(apple->geom_pending) ||
					READ_ONCE(apple->fault),
					msecs_to_jiffies(5000)))
			return -ETIMEDOUT;
		mutex_lock(&apple->submit_lock);
	}
	err = pvr_apple_wait_idle(apple, 5000000);
	if (err) {
		dev_err(apple_dev(apple), "GPU did not retire job %u\n",
			pvr_apple_completed_seq(apple) + 1);
		goto out_unlock;
	}
	if (apple->chip->write_out)
		pvr_apple_write_out(apple, APPLE_ENGINE_COMPUTE);
	pvr_apple_switch_vm(apple, vm_ctx);
	seq = ++apple->last_seq;
	apple->chip->write_compute(apple, seq, stream, ctx_state);
	wmb();
	/* ring indices wrap at the ring size, sequence numbers do not */
	WRITE_ONCE(*(__le32 *)(apple->heap + apple->layout.producer[APPLE_ENGINE_COMPUTE]),
		   cpu_to_le32(seq % APPLE_RING_ENTRIES));
	wmb();
	err = apple->chip->kick(apple);
	if (err)
		dev_err(apple_dev(apple), "doorbell for job %u failed: %d\n", seq, err);
	else
		err = seq;
out_unlock:
	mutex_unlock(&apple->submit_lock);
	return err;
}

static const char *pvr_apple_fence_driver_name(struct dma_fence *f)
{
	return PVR_DRIVER_NAME;
}

static const char *pvr_apple_fence_timeline_name(struct dma_fence *f)
{
	return "apple-gfx";
}

static const struct dma_fence_ops pvr_apple_fence_ops = {
	.get_driver_name = pvr_apple_fence_driver_name,
	.get_timeline_name = pvr_apple_fence_timeline_name,
};

static enum pvr_apple_engine pvr_apple_job_engine(const struct pvr_job *job)
{
	return job->type == DRM_PVR_JOB_TYPE_GEOMETRY ? APPLE_ENGINE_GEOM :
	       job->type == DRM_PVR_JOB_TYPE_FRAGMENT ? APPLE_ENGINE_FRAG : APPLE_ENGINE_COMPUTE;
}

/**
 * pvr_apple_job_ran() - Account a job's run_job (statistics only)
 * @job: The job.
 * @start: When its run_job began.
 *
 * Its wait from arming to run_job, and the time run_job took.
 */
void pvr_apple_job_ran(struct pvr_job *job, ktime_t start)
{
	struct pvr_apple *apple = to_apple(job->pvr_dev);
	enum pvr_apple_engine engine = pvr_apple_job_engine(job);
	ktime_t now = ktime_get();
	unsigned long flags;

	spin_lock_irqsave(&apple->fence_lock, flags);
	if (job->apple_armed)
		pvr_apple_stat_add(&apple->wait_us[engine], ktime_us_delta(start, job->apple_armed));
	pvr_apple_stat_add(&apple->run_us[engine], ktime_us_delta(now, start));
	if (engine == APPLE_ENGINE_FRAG && apple->geom_signalled) {
		pvr_apple_stat_add(&apple->geom_to_frag_us,
				   ktime_us_delta(start, apple->geom_signalled));
		apple->geom_signalled = 0;
	}
	spin_unlock_irqrestore(&apple->fence_lock, flags);
}

bool pvr_apple_fence_faulted(struct dma_fence *base)
{
	struct pvr_apple_fence *fence;

	if (!base || base->ops != &pvr_apple_fence_ops)
		return false;
	fence = container_of(base, struct pvr_apple_fence, base);
	return READ_ONCE(fence->firmware_fault);
}

/**
 * pvr_apple_mark_guilty() - Mark the context whose job hung the GPU
 * @pvr_dev: Target device.
 * @fence: Hardware fence of the job whose scheduler timed out.
 * @ctx: That job's context.
 *
 * Each queue's scheduler times out on its own, so the job that timed out
 * may be one that waited on a firmware ring behind another context's hung
 * job. An engine runs its jobs in order: the oldest pending one on @fence's
 * engine is the one the GPU is stuck on. Its context accepts no more jobs
 * (its owner sees the device lost); the others only lose the jobs that the
 * reset cancels. With no such job, @ctx is the guilty one.
 */
void pvr_apple_mark_guilty(struct pvr_device *pvr_dev, struct dma_fence *fence,
			   struct pvr_context *ctx)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	u64 engine = fence && fence->ops == &pvr_apple_fence_ops ?
		     fence->context - apple->fence_context : APPLE_ENGINES;
	struct pvr_apple_fence *head;
	unsigned long flags;

	spin_lock_irqsave(&apple->fence_lock, flags);
	head = engine < APPLE_ENGINES ?
	       list_first_entry_or_null(&apple->pending[engine], struct pvr_apple_fence, node) :
	       NULL;
	/* a fence with a scheduler is a queue's job (pvr_apple_fence_bind()) */
	if (head && head->sched && &head->base != fence) {
		struct pvr_queue *queue = container_of(head->sched, struct pvr_queue, scheduler);

		atomic_set(&queue->ctx->faulty, 1);
		if (queue->ctx != ctx)
			drm_warn(from_pvr_device(pvr_dev),
				 "Apple GPU job of another context hung: this one goes on\n");
	} else {
		atomic_set(&ctx->faulty, 1);
	}
	spin_unlock_irqrestore(&apple->fence_lock, flags);
}

/* Bind only hardware fences returned by a successful Apple submission. */
void pvr_apple_fence_bind(struct pvr_device *pvr_dev, struct dma_fence *base,
			  struct drm_gpu_scheduler *sched)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	struct pvr_apple_fence *fence;
	unsigned long flags;

	if (!base || base->ops != &pvr_apple_fence_ops)
		return;
	fence = container_of(base, struct pvr_apple_fence, base);
	spin_lock_irqsave(&apple->fence_lock, flags);
	fence->sched = sched;
	fence->submitted = ktime_get();
	WRITE_ONCE(apple->kick, fence->submitted);
	spin_unlock_irqrestore(&apple->fence_lock, flags);
}

/* MMU status fields and requestor names from the G5P fault decoder. */
struct pvr_apple_mmu_fault {
	bool valid, read;
	u8 type, level, requester, sideband, context;
	u64 va;
};

static struct pvr_apple_mmu_fault pvr_apple_mmu_fault_decode(u64 s)
{
	struct pvr_apple_mmu_fault f = {
		.valid = s & 1,
		.type = (s >> 1) & 3,
		.read = (s >> 3) & 1,
		.level = (s >> 4) & 3,
		.requester = (s >> 6) & 0x3f,
		.sideband = (s >> 12) & 0xff,
		.context = (s >> 20) & 0xff,
		.va = (s >> 24) & 0xfffffffff0ULL,
	};

	return f;
}

static const char *const pvr_apple_mmu_fault_types[4] = {
	"page-invalid",
	"type1",
	"read-only",
	"pm-meta-protected",
};

/* Requester names, iOS kext table 6ff5ed8 (16-byte {name, class} entries; read from the j71t
 * 16.7.10 kernelcache). A larger index prints its number only.
 */
static const char *const pvr_apple_mmu_requesters[] = {
	"META",
	"TLA",
	"HOST",
	"VDMM",
	"CDM",
	"IPP",
	"PM",
	"TILING",
	"MCU_TEXAS0",
	"PDS_TEXAS0",
	"PBE0_TEXAS0",
	"PBE1_TEXAS0",
	"VDMS_BLACKPEARL0",
	"IPF_BLACKPEARL0",
	"ISP_BLACKPEARL0",
	"TPF_BLACKPEARL0",
	"USCS_BLACKPEARL0",
	"PPP_BLACKPEARL0",
	"VCE_BLACKPEARL0",
	"FBCDC_BLACKPEARL0",
	"MCU_TEXAS1",
	"PDS_TEXAS1",
	"PBE0_TEXAS1",
	"PBE1_TEXAS1",
	"MCU_TEXAS2",
	"PDS_TEXAS2",
	"PBE0_TEXAS2",
	"PBE1_TEXAS2",
	"VDMS_BLACKPEARL1",
	"IPF_BLACKPEARL1",
	"ISP_BLACKPEARL1",
	"TPF_BLACKPEARL1",
	"USCS_BLACKPEARL1",
	"PPP_BLACKPEARL1",
	"VCE_BLACKPEARL1",
	"FBCDC_BLACKPEARL1",
	"MCU_TEXAS3",
	"PDS_TEXAS3",
	"PBE0_TEXAS3",
	"PBE1_TEXAS3",
	"MCU_TEXAS4",
	"PDS_TEXAS4",
	"PBE0_TEXAS4",
	"PBE1_TEXAS4",
	"VDMS_BLACKPEARL2",
	"IPF_BLACKPEARL2",
	"ISP_BLACKPEARL2",
	"TPF_BLACKPEARL2",
	"USCS_BLACKPEARL2",
	"PPP_BLACKPEARL2",
	"VCE_BLACKPEARL2",
	"FBCDC_BLACKPEARL2",
	"MCU_TEXAS5",
	"PDS_TEXAS5",
	"PBE0_TEXAS5",
	"PBE1_TEXAS5",
};

static const char *pvr_apple_mmu_requester(u32 requester)
{
	if (requester >= ARRAY_SIZE(pvr_apple_mmu_requesters))
		return "?";
	return pvr_apple_mmu_requesters[requester];
}

/* The firmware stopped on a fault: iOS reads these banks before resetting it. */
void pvr_apple_report_mmu_fault(struct pvr_apple *apple)
{
	u32 ctrl, power, state, highest;
	const char *reason;
	unsigned int bank;

	if (xchg(&apple->fault_reported, true))
		return;
	if (apple->chip->report_fault) {
		apple->chip->report_fault(apple);
		return;
	}
	if (!apple->chip->max_power_state) {
		dev_warn(apple_dev(apple), "GPU MMU fault licence refused: no licence for this chip\n");
		return;
	}
	ctrl = readl(apple->fender + FENDER_CTRL);
	power = readl(apple->fender + FENDER_POWER_STATE);
	state = power & 0xf;
	highest = apple->chip->max_power_state(apple);
	if (ctrl & BIT(29))
		reason = "power-down in progress";
	else if (power & FENDER_POWER_REQUEST)
		reason = "power request in flight";
	else if (!state || state > highest)
		reason = "state outside epoch range";
	else
		reason = NULL;
	if (reason) {
		dev_warn(apple_dev(apple),
			 "GPU MMU fault licence refused: %s (ctrl=%#x power=%#x max=%u)\n",
			 reason, ctrl, power, highest);
		return;
	}

	for (bank = 0; bank < 2; bank++) {
		u64 status = pvr_cr_read64(apple->pvr_dev, 0xe150 + bank * 8);
		struct pvr_apple_mmu_fault f = pvr_apple_mmu_fault_decode(status);

		dev_warn(apple_dev(apple),
			 "GPU MMU fault bank=%u va=0x%llx %s type=%s level=%u requestor=%u/%s context=%u valid=%u sideband=%u\n",
			 bank, f.va, f.read ? "read" : "write", pvr_apple_mmu_fault_types[f.type],
			 f.level, f.requester, pvr_apple_mmu_requester(f.requester), f.context,
			 f.valid, f.sideband);
	}
}

/*
 * A chip saw its firmware stop on a fault (an S8003 fault event, a T8010
 * RTKit crash). Latch it once per boot: waits for the firmware end at once,
 * the MMU state is captured, and the oldest bound job's scheduler resets
 * the GPU instead of waiting for its timeout.
 */
void pvr_apple_firmware_fault(struct pvr_apple *apple)
{
	if (xchg(&apple->fault, true))
		return;
	pvr_apple_report_mmu_fault(apple);
	atomic_set(&apple->fault_pending, 1);
	pvr_apple_firmware_event(apple);
}

/* A reset cancels every engine: fault only the oldest bound scheduler. */
static void pvr_apple_fault_pending(struct pvr_apple *apple)
{
	static const char *const names[APPLE_ENGINES] = {
		[APPLE_ENGINE_GEOM] = "geometry",
		[APPLE_ENGINE_FRAG] = "fragment",
		[APPLE_ENGINE_COMPUTE] = "compute",
	};
	struct pvr_apple_fence *fence, *oldest = NULL;
	struct drm_gpu_scheduler *sched = NULL;
	unsigned long flags;
	u64 seqno = 0;
	int engine, selected = 0;

	spin_lock_irqsave(&apple->fence_lock, flags);
	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		fence = list_first_entry_or_null(&apple->pending[engine],
					 struct pvr_apple_fence, node);
		/*
		 * A job its engine finished but the poll has not retired yet
		 * is not the one the firmware faulted on: faulting its
		 * scheduler found no job left, and the faulted one waited for
		 * its timeout (a texture test: geometry done, fragment
		 * hung 5 s). Take each engine's first unfinished job.
		 */
		if (apple->chip->fault_skips_done) {
			u32 done = pvr_apple_engine_done(apple, engine);

			while (fence && (s32)(done - (u32)fence->base.seqno) >= 0)
				fence = list_is_last(&fence->node, &apple->pending[engine]) ? NULL :
					list_next_entry(fence, node);
		}
		if (!fence || !fence->sched)
			continue;
		if (!oldest || ktime_before(fence->submitted, oldest->submitted)) {
			oldest = fence;
			selected = engine;
		}
	}
	if (oldest) {
		WRITE_ONCE(oldest->firmware_fault, true);
		sched = oldest->sched;
		seqno = oldest->base.seqno;
	}
	spin_unlock_irqrestore(&apple->fence_lock, flags);
	if (sched) {
		dev_warn(apple_dev(apple), "firmware fault: resetting via %s job seqno=%llu\n",
			 names[selected], seqno);
		drm_sched_fault(sched);
	}
}

/*
 * Consume the firmware's events. Completion is taken from the stamps, so the
 * events are only acknowledged: a full event ring stalls the firmware.
 */
static void pvr_apple_ack_events(struct pvr_apple *apple)
{
	unsigned long flags;
	u32 cons, prod;

	spin_lock_irqsave(&apple->event_lock, flags);
	cons = heap_read32(apple, apple->layout.event_consumer);
	prod = heap_read32(apple, apple->layout.event_producer);
	for (; cons != prod; cons = (cons + 1) % APPLE_RING_ENTRIES) {
		const u32 *e = apple->heap + apple->layout.events +
			       apple->layout.event_size * (cons % APPLE_RING_ENTRIES);

		/* type 1, 4: a fragment job finished (1, 2: a geometry job) */
		if (e[0] == 1 && e[1] == 4)
			apple->frag_events++;
		/*
		 * Others are not handled yet; iOS 10's AGXFirmware::
		 * drainFirmwareEventRing() answers type 8 (channel, value) with a
		 * device-control command {10, 2, value}, and type 4 can request a
		 * restart. Log them, so a job that waits on one is visible.
		 */
		else if (e[0] != 1)
			dev_warn_ratelimited(apple_dev(apple),
					     "firmware event %u: %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
					     cons, e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8]);
	}
	WRITE_ONCE(*(__le32 *)(apple->heap + apple->layout.event_consumer),
		   cpu_to_le32(prod));
	spin_unlock_irqrestore(&apple->event_lock, flags);
}

/*
 * The last fragment job whose retirement, free-list unregister included, is
 * done: the retirement stamp every fragment command names (+0x89c), which the
 * firmware writes before the type-1 event. One event may announce several
 * retirements, so the stamp is read as a watermark, never counted per event.
 * Its low byte is the job's sequence number; fewer than 256 are outstanding.
 */
static u32 pvr_apple_frag_retired_seq(struct pvr_apple *apple)
{
	u32 seq = READ_ONCE(apple->frag_seq), mark;

	rmb();	/* after the events that announced it */
	mark = heap_read32(apple, apple->layout.frag_retired);
	return seq - (u8)(seq - mark);
}

/* The retirement watermark, taking new events off the ring first */
static u32 pvr_apple_frag_events(struct pvr_apple *apple)
{
	pvr_apple_ack_events(apple);
	return pvr_apple_frag_retired_seq(apple);
}

/* Drop the runtime-PM references of @n jobs that left the pending lists. */
static void pvr_apple_jobs_retired(struct pvr_apple *apple, unsigned int n)
{
	struct device *dev = apple_dev(apple);
	unsigned long flags;

	if (!n)
		return;
	spin_lock_irqsave(&apple->fence_lock, flags);
	apple->retired_total += n;
	spin_unlock_irqrestore(&apple->fence_lock, flags);
	pm_runtime_mark_last_busy(dev);
	while (n--)
		pm_runtime_put_autosuspend(dev);
}

/**
 * pvr_apple_firmware_notify() - Record a firmware completion notification
 * @apple: Apple firmware state.
 *
 * For chips whose firmware signals completions over a mailbox rather than a
 * dedicated interrupt line. Runs in hard IRQ context; marks firmware events
 * active once observed so polling backs off to &pvr_apple_chip.irq_poll_us.
 */
void pvr_apple_firmware_notify(struct pvr_apple *apple)
{
	unsigned long flags;
	ktime_t now = ktime_get();

	if (apple->chip->fw_events && apple->chip->irq_poll_us)
		WRITE_ONCE(apple->fw_events_active, true);
	atomic64_inc(&apple->irqs);
	spin_lock_irqsave(&apple->fence_lock, flags);
	if (apple->kick) {
		pvr_apple_stat_add(&apple->irq_us, ktime_us_delta(now, apple->kick));
		apple->kick = 0;
	}
	if (!apple->irq_at)
		apple->irq_at = now;
	spin_unlock_irqrestore(&apple->fence_lock, flags);
	pvr_apple_firmware_event(apple);
}

/**
 * pvr_apple_firmware_event() - The firmware posted something: look now
 * @apple: Apple firmware state.
 *
 * Any context, hard IRQ included.
 */
void pvr_apple_firmware_event(struct pvr_apple *apple)
{
	/* After a terminal shutdown nothing may run the poll work again */
	if (!READ_ONCE(apple->stopping))
		mod_delayed_work(system_highpri_wq, &apple->poll_work, 0);
}

/**
 * pvr_apple_firmware_progress() - The firmware announced a finished job
 * @apple: Apple firmware state.
 *
 * For a chip's events(): check again soon, until the job is done in memory.
 */
void pvr_apple_firmware_progress(struct pvr_apple *apple)
{
	WRITE_ONCE(apple->fast_until, ktime_add_us(ktime_get(), PVR_APPLE_FAST_US));
}

static irqreturn_t pvr_apple_firmware_irq(int irq, void *data)
{
	struct pvr_apple *apple = data;
	ktime_t kick = READ_ONCE(apple->kick), now = ktime_get();

	/* At its source first, as Apple's kext does before it reads the rings */
	apple->chip->irq_ack(apple);
	atomic64_inc(&apple->irqs);
	if (kick) {
		WRITE_ONCE(apple->kick, 0);
		pvr_apple_stat_add(&apple->irq_us, ktime_us_delta(now, kick));
	}
	if (!READ_ONCE(apple->irq_at))
		WRITE_ONCE(apple->irq_at, now);
	if (apple->chip->irq_thread)
		return READ_ONCE(apple->stopping) ? IRQ_HANDLED : IRQ_WAKE_THREAD;
	pvr_apple_firmware_event(apple);
	return IRQ_HANDLED;
}

/*
 * &pvr_apple_chip.irq_thread: the completion check runs in the interrupt's
 * thread, as Apple's kext drains its rings in its interrupt event source's
 * work loop, not in a work item behind it.
 */
static irqreturn_t pvr_apple_firmware_irq_thread(int irq, void *data)
{
	pvr_apple_check(data, true);
	return IRQ_HANDLED;
}

/**
 * pvr_apple_firmware_irq_init() - Take the firmware's interrupt
 * @apple: Apple firmware state.
 * @irq: Its Linux interrupt number.
 *
 * For a chip's init(), with &pvr_apple_chip.irq_ack set. The interrupt is
 * enabled only while jobs are pending: an idle firmware raises it too.
 *
 * Return: 0 or a negative error; on error the jobs are polled for.
 */
int pvr_apple_firmware_irq_init(struct pvr_apple *apple, int irq)
{
	struct device *dev = apple_dev(apple);
	int err;

	if (!apple->chip->irq_ack || !apple->chip->irq_poll_us)
		return -EINVAL;
	if (apple->chip->irq_thread)
		err = devm_request_threaded_irq(dev, irq, pvr_apple_firmware_irq,
						pvr_apple_firmware_irq_thread,
						IRQF_NO_AUTOEN | IRQF_ONESHOT, "apple-gfx-fw", apple);
	else
		err = devm_request_irq(dev, irq, pvr_apple_firmware_irq, IRQF_NO_AUTOEN,
				       "apple-gfx-fw", apple);
	if (err)
		return err;
	apple->fw_irq = irq;
	return 0;
}

/* Enable the firmware's interrupt while jobs are pending; fence_lock held */
static void pvr_apple_fw_irq_set_locked(struct pvr_apple *apple, bool on)
{
	lockdep_assert_held(&apple->fence_lock);
	if (!apple->fw_irq || apple->fw_irq_on == on)
		return;
	apple->fw_irq_on = on;
	if (on)
		enable_irq(apple->fw_irq);
	else
		disable_irq_nosync(apple->fw_irq);
}

/* Signal the fences of retired jobs; check again while any are pending. */
static void pvr_apple_poll_work(struct work_struct *work)
{
	pvr_apple_check(container_of(work, struct pvr_apple, poll_work.work), false);
}

/*
 * The completion check: from the poll work, or on a chip with
 * &pvr_apple_chip.irq_thread from the firmware interrupt's thread
 * (@from_irq). Both may run at once: the fences are retired under
 * fence_lock, the rings drained under the chip's own lock.
 */
static void pvr_apple_check(struct pvr_apple *apple, bool from_irq)
{
	struct pvr_apple_fence *fence, *tmp;
	unsigned int retired = 0, us;
	bool pending = false, irq_on, had_irq = false;
	ktime_t now, irq_at;
	int engine;

	if (READ_ONCE(apple->stopping))
		return;
	atomic64_inc(&apple->polls);
	if (!apple->chip->events)
		pvr_apple_ack_events(apple);
	if (apple->chip->fault_recorded && !READ_ONCE(apple->fault) &&
	    apple->chip->fault_recorded(apple))
		pvr_apple_firmware_fault(apple);
	if (atomic_xchg(&apple->fault_pending, 0))
		pvr_apple_fault_pending(apple);
	if (apple->chip->write_out &&
	    (!list_empty_careful(&apple->pending[APPLE_ENGINE_COMPUTE]) ||
	     !list_empty_careful(&apple->pending[APPLE_ENGINE_FRAG]))) {
		if (mutex_trylock(&apple->submit_lock)) {
			if (!list_empty_careful(&apple->pending[APPLE_ENGINE_COMPUTE]))
				pvr_apple_write_out(apple, APPLE_ENGINE_COMPUTE);
			if (!list_empty_careful(&apple->pending[APPLE_ENGINE_FRAG]))
				pvr_apple_write_out(apple, APPLE_ENGINE_FRAG);
			mutex_unlock(&apple->submit_lock);
		}
	}
	spin_lock_irq(&apple->fence_lock);
	now = ktime_get();
	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		u32 done = pvr_apple_engine_wb_done(apple, engine);

		/* a compute or fragment job's fence waits for its write-out */
		if ((engine == APPLE_ENGINE_COMPUTE || engine == APPLE_ENGINE_FRAG) &&
		    apple->chip->write_out &&
		    (s32)(done - READ_ONCE(apple->wb_seq[engine])) > 0)
			done = READ_ONCE(apple->wb_seq[engine]);
		list_for_each_entry_safe(fence, tmp, &apple->pending[engine], node) {
			if ((s32)(done - (u32)fence->base.seqno) < 0)
				break;
			list_del_init(&fence->node);
			if (fence->submitted) {
				u64 job_us = ktime_us_delta(ktime_get(), fence->submitted);

				apple->job_us_last[engine] = job_us;
				apple->job_us_max[engine] = max(apple->job_us_max[engine], job_us);
				apple->job_us_sum[engine] += job_us;
				apple->job_us_n[engine]++;
			}
			if (apple->chip->job_retired)
				apple->chip->job_retired(apple, engine, (u32)fence->base.seqno);
			dma_fence_signal_locked(&fence->base);
			dma_fence_put(&fence->base);
			retired++;
			if (engine == APPLE_ENGINE_GEOM)
				apple->geom_signalled = now;
		}
		pending |= !list_empty(&apple->pending[engine]);
	}
	/* statistics: the interrupt that led to these signals; none kept once idle */
	/*
	 * Statistics: an interrupt that came before this check is this
	 * check's, whether it found a job or not (one whose job a poll had
	 * retired first must not be charged to the next job); one that came
	 * while it ran (after @now) is the next check's.
	 */
	irq_at = READ_ONCE(apple->irq_at);
	if (irq_at && !ktime_after(irq_at, now)) {
		had_irq = true;
		WRITE_ONCE(apple->irq_at, 0);
		pvr_apple_stat_add(&apple->irq_to_check_us, ktime_us_delta(now, irq_at));
		if (retired) {
			pvr_apple_stat_add(&apple->irq_to_signal_us,
					   ktime_us_delta(ktime_get(), irq_at));
			apple->retired_after_irq += retired;
		} else {
			apple->irq_empty++;
			/* the checks it starts are its own (below) */
			if (from_irq || apple->chip->fw_events)
				apple->irq_recheck_at = irq_at;
		}
		if (apple->chip->irq_checked) {
			apple->chip->irq_checked(apple, retired, apple->retired_since_irq);
			apple->retired_since_irq = false;
		}
	} else if (retired && apple->irq_recheck_at) {
		/* found by the re-check an interrupt that came too early started */
		pvr_apple_stat_add(&apple->irq_recheck_to_signal_us,
				   ktime_us_delta(ktime_get(), apple->irq_recheck_at));
		apple->irq_recheck_at = 0;
		apple->retired_after_irq_recheck += retired;
		apple->retired_since_irq = true;
	} else if (retired) {
		apple->retired_by_poll += retired;
		apple->retired_since_irq = true;
	}
	if (!pending) {
		hrtimer_try_to_cancel(&apple->poll_timer);
		WRITE_ONCE(apple->kick, 0);
		WRITE_ONCE(apple->irq_at, 0);
		apple->irq_recheck_at = 0;
		apple->poll_us = 0;
	}
	if (!pending && apple->busy_since) {
		u64 ns = ktime_to_ns(ktime_sub(ktime_get(), apple->busy_since));

		apple->busy_ns += ns;
		apple->busy_total_ns += ns;
		apple->busy_since = 0;
	}
	pvr_apple_fw_irq_set_locked(apple, pending);
	irq_on = apple->fw_irq_on || READ_ONCE(apple->fw_events_active);
	if (pending && !irq_on) {
		unsigned int base_us = max(READ_ONCE(pvr_apple_poll_us), 10U);
		unsigned int max_us = max(base_us, 250U);

		if (retired || !apple->poll_us)
			apple->poll_us = base_us;
		else
			apple->poll_us = min(apple->poll_us * 2, max_us);
		us = apple->poll_us;
	} else {
		us = max(READ_ONCE(pvr_apple_poll_us), 10U);
	}
	spin_unlock_irq(&apple->fence_lock);
	pvr_apple_jobs_retired(apple, retired);
	/* Completion stamps need no touch. Signal first, then let S8003
	 * touch and drain its rings. A10 acknowledgement above is unchanged.
	 */
	if (apple->chip->events)
		apple->chip->events(apple);

	if (!pending || READ_ONCE(apple->stopping))
		return;
	/*
	 * An interrupt that found its job not yet done in memory: the
	 * firmware is ahead of its stamp. Check again soon, not only at the
	 * backup period.
	 */
	if ((from_irq && !retired) || (had_irq && apple->chip->fw_events)) {
		pvr_apple_firmware_progress(apple);
		/* a chip's own, shorter first re-check */
		if (from_irq && !retired && apple->chip->recheck_us) {
			us = apple->chip->recheck_us(apple);
			hrtimer_start(&apple->poll_timer, us_to_ktime(max(us, 5U)), HRTIMER_MODE_REL);
			return;
		}
	}
	/*
	 * Completions arrive by interrupt: the firmware's interrupt line, or
	 * on T8010/T8011 its RTKit completion message. With either, check
	 * again soon only after an announced completion; otherwise the slower
	 * period (1 ms on T8010/T8011) is only a fallback behind the
	 * interrupt. Without one, poll with bounded exponential backoff from
	 * apple_poll_us up to 250 us so short jobs finish promptly without
	 * inflating devfreq busy time or waking the CPU at 10 kHz.
	 */
	if (irq_on && !ktime_before(ktime_get(), READ_ONCE(apple->fast_until)))
		us = apple->chip->poll_us ? apple->chip->poll_us(apple) : apple->chip->irq_poll_us;
	hrtimer_start(&apple->poll_timer, us_to_ktime(max(us, 10U)), HRTIMER_MODE_REL);
}

static enum hrtimer_restart pvr_apple_poll_timer(struct hrtimer *timer)
{
	struct pvr_apple *apple = container_of(timer, struct pvr_apple, poll_timer);

	if (!READ_ONCE(apple->stopping))
		mod_delayed_work(system_highpri_wq, &apple->poll_work, 0);
	return HRTIMER_NORESTART;
}

/**
 * pvr_apple_report_hang() - Log the firmware's job state for a timed-out job
 * @pvr_dev: Target device.
 * @fence: The job's hardware fence (its context names the engine).
 *
 * Tells a job the GPU never finished (its engine's stamp below the job's
 * sequence number) from one whose completion was missed (stamp at or past
 * it), with the submission counters and ring indices to compare.
 */
void pvr_apple_report_hang(struct pvr_device *pvr_dev, struct dma_fence *fence)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	static const char *const names[] = { "compute", "geometry", "fragment" };
	unsigned int engine = fence ? (unsigned int)(fence->context - apple->fence_context) : 3;

	if (!fence || engine >= APPLE_ENGINES) {
		dev_err(apple_dev(apple), "hang: job without an Apple fence\n");
		return;
	}
	/*
	 * Each engine's scheduler times out on its own, so two reports and two
	 * resets can run at once: under submit_lock, and the chip's registers
	 * only while the firmware runs. A reset already in progress may have
	 * stopped the GPU and gated its domain, and a register read there does
	 * not return.
	 */
	guard(mutex)(&apple->submit_lock);
	if (!apple->booted || pm_runtime_status_suspended(apple_dev(apple))) {
		dev_err(apple_dev(apple), "hang: %s job %llu; the GPU is already being reset\n",
			engine < ARRAY_SIZE(names) ? names[engine] : "?", fence->seqno);
		return;
	}
	dev_err(apple_dev(apple),
		"hang: %s job %llu%s; stamps geometry %u fragment %u compute %u; submitted geometry %u fragment %u compute %u; fragment retired %#x; rings ta %#x 3d %#x; events %#x/%#x\n",
		engine < ARRAY_SIZE(names) ? names[engine] : "?", fence->seqno,
		dma_fence_is_signaled(fence) ? " (signalled)" : "",
		pvr_apple_engine_done(apple, APPLE_ENGINE_GEOM),
		pvr_apple_engine_done(apple, APPLE_ENGINE_FRAG), pvr_apple_completed_seq(apple),
		apple->ta_seq, apple->frag_seq, apple->last_seq, pvr_apple_frag_retired(apple),
		heap_read32(apple, apple->layout.producer[APPLE_ENGINE_GEOM]),
		heap_read32(apple, apple->layout.producer[APPLE_ENGINE_FRAG]),
		heap_read32(apple, apple->layout.event_producer),
		heap_read32(apple, apple->layout.event_consumer));
	if (apple->chip->report_hang)
		apple->chip->report_hang(apple);
}

/* No job is ordered after the scenes submitted so far any more */
static void pvr_apple_forget_scenes(struct pvr_apple *apple)
{
	dma_fence_put(apple->last_frag);
	apple->last_frag = NULL;
	dma_fence_put(apple->prev_frag);
	apple->prev_frag = NULL;
	dma_fence_put(apple->last_geom);
	apple->last_geom = NULL;
	dma_fence_put(apple->last_compute);
	apple->last_compute = NULL;
}

static unsigned int pvr_apple_cancel_fences(struct pvr_apple *apple, int error)
{
	struct pvr_apple_fence *fence, *tmp;
	unsigned int cancelled = 0;
	int engine;

	if (READ_ONCE(apple->stopping)) {
		/* Terminal: retain storage and never wait for blocked worker activity. */
		hrtimer_try_to_cancel(&apple->poll_timer);
		cancel_delayed_work(&apple->poll_work);
	} else {
		/* Each rearms the other. Normal teardown joins both pollers. */
		hrtimer_cancel(&apple->poll_timer);
		cancel_delayed_work_sync(&apple->poll_work);
		hrtimer_cancel(&apple->poll_timer);
	}
	spin_lock_irq(&apple->fence_lock);
	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		list_for_each_entry_safe(fence, tmp, &apple->pending[engine], node) {
			list_del_init(&fence->node);
			dma_fence_set_error(&fence->base, error);
			dma_fence_signal_locked(&fence->base);
			dma_fence_put(&fence->base);
			cancelled++;
		}
	}
	pvr_apple_fw_irq_set_locked(apple, false);
	spin_unlock_irq(&apple->fence_lock);
	pvr_apple_jobs_retired(apple, cancelled);
	return cancelled;
}

/**
 * pvr_apple_submit_compute_job() - Queue a compute job on the GFX firmware
 * @pvr_dev: Target device.
 * @vm_ctx: GPU VM the job runs in.
 * @stream: GPU address of the CDM control stream.
 * @ctx_state: GPU address of the CDM context-state buffer.
 *
 * Return: a fence signalled when the job retires, or an ERR_PTR().
 */
/* The fence of job @seq on @engine, which the poll work signals; @seq < 0 is an error. */
static struct dma_fence *pvr_apple_job_fence(struct pvr_apple *apple, struct pvr_apple_fence *fence,
					     enum pvr_apple_engine engine, int seq,
					     s64 irqs_before)
{
	bool kick_poll = true, saw_irq = false;

	if (seq < 0) {
		kfree(fence);
		return ERR_PTR(seq);
	}
	dma_fence_init(&fence->base, &pvr_apple_fence_ops, &apple->fence_lock,
		       apple->fence_context + engine, (u32)seq);
	/* One reference for the pending list, one for the caller */
	dma_fence_get(&fence->base);
	spin_lock_irq(&apple->fence_lock);
	if (!apple->busy_since)
		apple->busy_since = ktime_get();
	apple->poll_us = 0;
	list_add_tail(&fence->node, &apple->pending[engine]);
	pvr_apple_fw_irq_set_locked(apple, true);
	if (READ_ONCE(apple->fw_events_active) && apple->chip->irq_poll_us) {
		u32 done = pvr_apple_engine_done(apple, engine);

		if (engine == APPLE_ENGINE_FRAG && !apple->chip->engine_done) {
			u32 retired = pvr_apple_frag_retired_seq(apple);

			if ((s32)(retired - done) < 0)
				done = retired;
		}
		if (atomic64_read(&apple->irqs) != irqs_before) {
			saw_irq = true;
		} else if ((s32)(done - (u32)seq) < 0) {
			kick_poll = false;
			if (!READ_ONCE(apple->stopping) && !hrtimer_is_queued(&apple->poll_timer))
				hrtimer_start(&apple->poll_timer,
					      us_to_ktime(apple->chip->irq_poll_us),
					      HRTIMER_MODE_REL);
		}
	}
	spin_unlock_irq(&apple->fence_lock);
	if (saw_irq)
		pvr_apple_firmware_progress(apple);
	if (kick_poll)
		pvr_apple_firmware_event(apple);
	return &fence->base;
}

/*
 * The job worker may allocate only without reclaim on a chip whose BOs can
 * be evicted: the shrinker can then wait for the jobs this worker runs.
 * Other chips allocate there as before.
 */
static gfp_t pvr_apple_job_gfp(struct pvr_apple *apple)
{
	return apple->chip->vm_evictable ? GFP_NOWAIT : GFP_KERNEL;
}

/**
 * pvr_apple_job_fence_alloc() - Allocate a job's fence with the job
 *
 * Called in the submitting process, which may wait for memory. The job
 * worker could only allocate without reclaim on a chip whose BOs can be
 * evicted, and under memory pressure that failed: the job then never ran,
 * while the job paired with it still reached the firmware.
 *
 * Return: the fence for pvr_apple_take_fence(), or NULL.
 */
void *pvr_apple_job_fence_alloc(void)
{
	return kzalloc(sizeof(struct pvr_apple_fence), GFP_KERNEL);
}

/* The job's own fence if it has one, else one allocated here, in the job worker */
static struct pvr_apple_fence *pvr_apple_take_fence(struct pvr_apple *apple, struct pvr_job *job)
{
	struct pvr_apple_fence *fence = job->apple_fence;

	if (fence) {
		job->apple_fence = NULL;
		return fence;
	}
	return kzalloc(sizeof(*fence), pvr_apple_job_gfp(apple));
}

struct dma_fence *pvr_apple_submit_compute_job(struct pvr_device *pvr_dev,
					       struct pvr_vm_context *vm_ctx, u64 stream,
					       u64 ctx_state)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	struct pvr_apple_fence *fence;
	s64 irqs_before;

	fence = kzalloc(sizeof(*fence), pvr_apple_job_gfp(apple));
	if (!fence)
		return ERR_PTR(-ENOMEM);
	irqs_before = atomic64_read(&apple->irqs);
	return pvr_apple_job_fence(apple, fence, APPLE_ENGINE_COMPUTE,
				   pvr_apple_submit_compute(apple, vm_ctx, stream, ctx_state),
				   irqs_before);
}

/**
 * pvr_apple_wait_file_jobs() - Retire submitted jobs before a file's objects go
 * @pvr_dev: Target device.
 *
 * A client that exits with a render in flight closes its file while the
 * firmware still runs the render's fragment job. File close unmaps the
 * file's VM (pvr_destroy_contexts_for_file()); doing that under the job
 * left it unfinished and the firmware stuck, no later job ran (a client
 * exiting right after its submit shows it). Called once the file's contexts are destroyed, so no new
 * job of the file can start.
 */
void pvr_apple_wait_file_jobs(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	int err;

	mutex_lock(&apple->submit_lock);
	err = pvr_apple_wait_idle(apple, 5000000);
	mutex_unlock(&apple->submit_lock);
	if (err)
		dev_err(apple_dev(apple), "GPU did not retire its jobs before a file closed\n");
}

/**
 * pvr_apple_quiesce() - Retire every submitted job before the device goes away
 * @pvr_dev: Target device.
 *
 * Userspace may exit before its last job's fence is signalled, leaving the
 * job to be freed later from the scheduler. Wait for the GPU, signal the
 * fences now, and run the scheduler's free_job work and the context releases
 * it queues, so that no job outlives pvr_remove().
 */
void pvr_apple_quiesce(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	int err;

	mutex_lock(&apple->submit_lock);
	err = apple->booted ? pvr_apple_wait_idle(apple, 5000000) : 0;
	mutex_unlock(&apple->submit_lock);

	if (err) {
		dev_err(apple_dev(apple), "GPU did not retire its jobs before removal\n");
		pvr_apple_cancel_fences(apple, -ETIMEDOUT);
	} else if (apple->booted) {
		mod_delayed_work(system_highpri_wq, &apple->poll_work, 0);
		flush_delayed_work(&apple->poll_work);
	}
	/* free_job first, then the context releases it queued */
	flush_workqueue(pvr_dev->sched_wq);
	flush_workqueue(pvr_dev->sched_wq);
}

/**
 * pvr_apple_mmu_flush() - Invalidate GPU context 0's TLB before the next job
 * @pvr_dev: Target device.
 *
 * Page-table updates of the VM GPU context 0 runs on must not be hidden by
 * stale TLB entries. The firmware compares each context's generation with
 * the one it acknowledged and invalidates on a change (fw 0x18530).
 * Called from pvr_mmu_flush_exec().
 */
void pvr_apple_mmu_flush(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	__le32 *gen = (__le32 *)(apple->heap + apple->layout.mmu_gen);

	if (apple->chip->mmu_flush) {
		apple->chip->mmu_flush(apple);
		return;
	}

	/*
	 * May run in atomic context, so no lock: only the host writes the
	 * generation, and any change makes the firmware invalidate. A bump
	 * racing with pvr_apple_switch_vm() still changes the value.
	 */
	WRITE_ONCE(*gen, cpu_to_le32(le32_to_cpu(READ_ONCE(*gen)) + 0x400000));
	wmb();
}

/*
 * Switch GPU context 0 back to the kernel VM once its jobs have retired, so
 * that the firmware never walks page tables that are about to be freed.
 */
static void pvr_apple_switch_to_kernel_vm(struct pvr_apple *apple, struct pvr_vm_context *only_if)
{
	struct pvr_device *pvr_dev = apple->pvr_dev;

	mutex_lock(&apple->submit_lock);
	/* Powered off, the firmware starts again on the kernel VM. */
	if (apple->booted &&
	    (!only_if || pvr_vm_get_page_table_root_addr(only_if) == apple->vm_root)) {
		if (pvr_apple_wait_idle(apple, 5000000))
			dev_err(apple_dev(apple), "jobs did not retire before a VM switch\n");
		pvr_apple_switch_vm(apple, pvr_dev->kernel_vm_ctx);
	}
	mutex_unlock(&apple->submit_lock);
}

/**
 * pvr_apple_vm_fini() - A VM context is about to be freed
 * @pvr_dev: Target device.
 * @vm_ctx: The VM context.
 */
void pvr_apple_vm_fini(struct pvr_device *pvr_dev, struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple *apple = to_apple(pvr_dev);

	if (vm_ctx == pvr_dev->kernel_vm_ctx)
		return;
	if (apple->chip->vm_fini)
		apple->chip->vm_fini(apple, vm_ctx);
	if (!apple->booted)
		return;
	pvr_apple_switch_to_kernel_vm(apple, vm_ctx);
}

/*
 * Render jobs. The firmware takes a geometry job's parameter-manager state
 * (one slot, one free-list descriptor) and keeps the scene in the parameter
 * manager until the fragment job on the same slot has run, so scenes are
 * serialized: each geometry job waits for the previous fragment job
 * (pvr_apple_job_add_deps()). Each engine has one command area, so a job
 * also waits for the engine's previous job before it is written.
 */
/* Fragment jobs the firmware has retired: work ring 1's first index word */
static u32 pvr_apple_frag_retired(struct pvr_apple *apple)
{
	return heap_read32(apple, apple->layout.frag_ring);
}

static int pvr_apple_queue_render(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx,
				  enum pvr_apple_engine engine, const void *job,
				  struct pvr_free_list *fl)
{
	bool vm_switch;
	u32 seq;
	int err;

	mutex_lock(&apple->submit_lock);
	err = pvr_apple_wait_engine(apple, engine, pvr_apple_engine_last(apple, engine), 5000000);
	vm_switch = pvr_vm_get_page_table_root_addr(vm_ctx) != apple->vm_root;
	if (!err && (vm_switch || engine == APPLE_ENGINE_GEOM))
		err = pvr_apple_wait(apple, apple->last_seq, 5000000);
	if (!err && vm_switch)
		err = pvr_apple_wait_idle(apple, 5000000);
	if (err) {
		dev_err(apple_dev(apple), "GPU did not retire its %s job\n",
			engine == APPLE_ENGINE_GEOM ? "geometry" : "fragment");
		goto out_unlock;
	}
	/*
	 * A fragment job's stamp is written before the firmware retires it, and
	 * the retirement unregisters the free list (fw 0x13144 / 0x8d6c).
	 * Before reusing a scene slot, wait for the fragment job on that slot
	 * (frag_seq with one scene or on a VM switch, frag_seq - 1 with two
	 * alternating scenes on the same VM) to retire.
	 */
	if (!err && engine == APPLE_ENGINE_GEOM) {
		bool two_scenes = !vm_switch && apple->chip->scenes > 1 &&
				  (!apple->chip->vm_scenes ||
				   apple->chip->vm_scenes(apple, vm_ctx) > 1);
		u32 next_ta = apple->ta_seq + 1;
		u32 wait_frag = two_scenes ? (next_ta > 2 ? next_ta - 2 : 0) : apple->frag_seq;

		if (wait_frag) {
			u32 retired;

			err = read_poll_timeout(pvr_apple_frag_retired, retired,
						(s8)((retired & 0xff) - (wait_frag & 0xff)) >= 0,
						20, 1000000, false, apple);
			if (err)
				dev_err(apple_dev(apple),
					"firmware did not retire fragment job %u\n",
					wait_frag);
			/*
			 * The ring index advances before the retirement has unregistered
			 * the free list; the retirement stamp is written after.
			 */
			if (!err) {
				u32 events;

				err = read_poll_timeout(pvr_apple_frag_events, events,
							(s32)(events - wait_frag) >= 0,
							20, 1000000, false, apple);
				if (err) {
					dev_err(apple_dev(apple),
						"fragment job %u not retired (retirement stamp %u)\n",
						wait_frag, events);
					err = 0;
				}
			}
		}
	}
	if (err)
		goto out_unlock;
	if (apple->chip->write_out && engine == APPLE_ENGINE_GEOM &&
	    pvr_apple_engine_wb_done(apple, APPLE_ENGINE_FRAG) == apple->frag_seq)
		pvr_apple_write_out(apple, APPLE_ENGINE_FRAG);
	/*
	 * A fragment job without its geometry job crashes the firmware: its
	 * Start3D loads a null free-list entry (fw 0x1703c -> 0x16634). That
	 * happens when the geometry job failed, as after a reset, whose
	 * cancelled geometry fences still release the fragment jobs waiting
	 * on them. End such a job instead.
	 */
	if (engine == APPLE_ENGINE_FRAG &&
	    (!apple->geom_pending ||
	     apple->geom_vm_root != pvr_vm_get_page_table_root_addr(vm_ctx))) {
		dev_warn_ratelimited(apple_dev(apple),
				     "fragment job without a geometry job: not run\n");
		err = -ECANCELED;
		goto out_unlock;
	}
	pvr_apple_switch_vm(apple, vm_ctx);
	if (engine == APPLE_ENGINE_GEOM) {
		apple->geom_pending++;
		apple->geom_vm_root = pvr_vm_get_page_table_root_addr(vm_ctx);
		seq = ++apple->ta_seq;
		apple->chip->write_geom(apple, seq, job);
	} else {
		apple->geom_pending--;
		if (!apple->geom_pending)
			wake_up_all(&apple->geom_done_wq);
		seq = ++apple->frag_seq;
		apple->chip->write_frag(apple, seq, job);
	}
	wmb();
	WRITE_ONCE(*(__le32 *)(apple->heap + apple->layout.producer[engine]),
		   cpu_to_le32(seq % APPLE_RING_ENTRIES));
	wmb();
	err = apple->chip->kick(apple);
	if (!err)
		err = seq;
out_unlock:
	mutex_unlock(&apple->submit_lock);
	return err;
}

/**
 * pvr_apple_submit_render_job() - Queue a geometry or fragment job
 * @job: The job, its command decoded with pvr_apple_cmd_{geom,frag}_stream.
 *
 * Return: a fence signalled when the job retires, or an ERR_PTR().
 */
struct dma_fence *pvr_apple_submit_render_job(struct pvr_job *job)
{
	struct pvr_apple *apple = to_apple(job->pvr_dev);
	struct pvr_apple_fence *fence;
	enum pvr_apple_engine engine;
	s64 irqs_before;
	void *hw;
	int seq;

	if (job->type == DRM_PVR_JOB_TYPE_FRAGMENT &&
	    job->fw_ccb_cmd_type == ROGUE_FWIF_CCB_CMD_TYPE_FRAG_PR)
		return ERR_PTR(-EOPNOTSUPP);	/* partial renders: not yet */
	if (apple->chip->submit)
		return pvr_apple_submit_job(job);

	fence = pvr_apple_take_fence(apple, job);
	hw = kmalloc(apple->chip->render_job_size, pvr_apple_job_gfp(apple));
	if (!fence || !hw) {
		kfree(fence);
		kfree(hw);
		return ERR_PTR(-ENOMEM);
	}
	if (job->type == DRM_PVR_JOB_TYPE_GEOMETRY) {
		engine = APPLE_ENGINE_GEOM;
		apple->chip->prepare_geom(hw, job);
	} else {
		engine = APPLE_ENGINE_FRAG;
		apple->chip->prepare_frag(hw, job);
	}
	irqs_before = atomic64_read(&apple->irqs);

	seq = pvr_apple_queue_render(apple, job->ctx->vm_ctx, engine, hw,
				     engine == APPLE_ENGINE_GEOM ?
					     job->hwrt->hwrt_dataset->free_lists[0] : NULL);
	kfree(hw);
	return pvr_apple_job_fence(apple, fence, engine, seq, irqs_before);
}

/**
 * pvr_apple_submit_job() - Queue a job on a chip that writes its jobs itself
 * @job: The job, its command decoded with the chip's stream definitions.
 *
 * Return: a fence signalled when the job retires, or an ERR_PTR().
 */
struct dma_fence *pvr_apple_submit_job(struct pvr_job *job)
{
	struct pvr_apple *apple = to_apple(job->pvr_dev);
	enum pvr_apple_engine engine = job->type == DRM_PVR_JOB_TYPE_GEOMETRY ? APPLE_ENGINE_GEOM :
				       job->type == DRM_PVR_JOB_TYPE_FRAGMENT ? APPLE_ENGINE_FRAG :
				       APPLE_ENGINE_COMPUTE;
	struct pvr_apple_fence *fence;
	s64 irqs_before;

	fence = pvr_apple_take_fence(apple, job);
	if (!fence)
		return ERR_PTR(-ENOMEM);
	irqs_before = atomic64_read(&apple->irqs);
	return pvr_apple_job_fence(apple, fence, engine, apple->chip->submit(apple, job),
				   irqs_before);
}

/**
 * pvr_apple_job_add_deps() - Order a job against the parameter manager's scene
 * @job: Job about to be armed.
 *
 * The firmware holds one scene at a time, built by a geometry job and
 * consumed by the next fragment job. A geometry job waits for the last
 * fragment job pushed, on any context; a fragment job waits for the last
 * geometry job. IMG's firmware orders a geometry/fragment pair itself; the
 * HWRT reservation does not, as a job's fence is added to it only after all
 * jobs of a submission collected their dependencies.
 *
 * A chip may hold two scenes of one VM (&pvr_apple_chip.scenes,
 * &pvr_apple_chip.vm_scenes): a geometry job then waits for the fragment job
 * before the last one if the last one is its own VM's, and a fragment job
 * for its geometry job to be submitted rather than finished
 * (pvr_apple_job_armed()). A chip with one scene whose firmware orders the
 * pair (&pvr_apple_chip.joint) keeps the geometry job's wait for the last
 * fragment job and lets the fragment job follow its geometry job's submit.
 *
 * Return: 0 or a negative error.
 */
int pvr_apple_job_add_deps(struct pvr_job *job)
{
	struct pvr_apple *apple = to_apple(job->pvr_dev);
	struct dma_fence *last, *last_sched = NULL, *last_comp = NULL;
	unsigned int scenes = 1;
	int err;

	if (job->type != DRM_PVR_JOB_TYPE_GEOMETRY &&
	    job->type != DRM_PVR_JOB_TYPE_FRAGMENT &&
	    job->type != DRM_PVR_JOB_TYPE_COMPUTE)
		return 0;
	spin_lock_irq(&apple->fence_lock);
	if (job->type == DRM_PVR_JOB_TYPE_COMPUTE) {
		last = dma_fence_get(apple->last_frag);
		spin_unlock_irq(&apple->fence_lock);
		return last ? drm_sched_job_add_dependency(&job->base, last) : 0;
	}
	/* Take this VM's first scene even when another VM rendered last. */
	if (job->type == DRM_PVR_JOB_TYPE_GEOMETRY && apple->chip->vm_scenes)
		scenes = apple->chip->vm_scenes(apple, job->ctx->vm_ctx);
	if (job->type == DRM_PVR_JOB_TYPE_FRAGMENT) {
		last = apple->last_geom;
	} else {
		last_comp = dma_fence_get(apple->last_compute);
		if (apple->chip->scenes > 1 && apple->last_frag_vm == job->ctx->vm_ctx &&
		    scenes > 1) {
			last = apple->prev_frag;
			/*
			 * Keep the previous pair's fragment job scheduled before this
			 * geometry job runs, even across contexts in the same VM or
			 * uncombined submits, so s8003_submit_geom() cannot reclaim
			 * that scene's PM set while its td_seq is still 0.
			 */
			if (apple->last_frag) {
				struct drm_sched_fence *s = to_drm_sched_fence(apple->last_frag);

				if (s)
					last_sched = dma_fence_get(&s->scheduled);
			}
		} else {
			last = apple->last_frag;
		}
	}
	last = dma_fence_get(last);
	spin_unlock_irq(&apple->fence_lock);
	err = last ? drm_sched_job_add_dependency(&job->base, last) : 0;
	if (!err && last_comp) {
		err = drm_sched_job_add_dependency(&job->base, last_comp);
		last_comp = NULL;
	}
	dma_fence_put(last_comp);
	if (err) {
		dma_fence_put(last_sched);
		return err;
	}
	return last_sched ? drm_sched_job_add_dependency(&job->base, last_sched) : 0;
}

/**
 * pvr_apple_fw_dep() - Whether @f can be ordered in the firmware for @job
 * @job: Render job collecting sync dependencies.
 * @f: Unwrapped dependency fence.
 *
 * Return: true iff @f is an unsignaled finished fence of another render job
 * in the same VM on the same Apple device and the chip supports firmware-side
 * render waits. Cross-VM scenes are already serialized on the CPU by
 * pvr_apple_job_add_deps().
 */
bool pvr_apple_fw_dep(struct pvr_job *job, struct dma_fence *f)
{
	struct pvr_apple *apple = to_apple(job->pvr_dev);
	struct drm_sched_fence *s;
	struct pvr_queue *queue;
	bool joint_only;

	if (!apple || !READ_ONCE(pvr_apple_fw_deps_param))
		return false;
	joint_only = !apple->chip->fw_render_deps;
	if (joint_only && !(apple->chip->joint && apple->chip->joint(apple)))
		return false;
	if (job->type != DRM_PVR_JOB_TYPE_GEOMETRY &&
	    job->type != DRM_PVR_JOB_TYPE_FRAGMENT)
		return false;
	if (!f || dma_fence_is_signaled(f))
		return false;
	s = to_drm_sched_fence(f);
	if (!s || f != &s->finished)
		return false;
	if (!pvr_apple_sched_is_render(s->sched))
		return false;
	queue = container_of(s->sched, struct pvr_queue, scheduler);
	if (joint_only && (job->type != DRM_PVR_JOB_TYPE_FRAGMENT ||
			   queue->type != DRM_PVR_JOB_TYPE_GEOMETRY))
		return false;
	return queue->ctx->pvr_dev == job->pvr_dev &&
	       queue->ctx->vm_ctx == job->ctx->vm_ctx;
}

/**
 * pvr_apple_job_add_fw_dep() - Record a firmware-held render dependency
 * @job: Render job collecting sync dependencies.
 * @uf: Borrowed render finished fence (from dma_fence_unwrap_for_each()).
 *
 * Waits in drm_sched only until @uf's job is scheduled into the firmware ring,
 * and saves @uf in @job->apple_fw_deps so the chip's submit path emits a
 * firmware stamp wait for it (pvr_apple_job_fw_deps()).
 *
 * Return: 0 or a negative error.
 */
int pvr_apple_job_add_fw_dep(struct pvr_job *job, struct dma_fence *uf)
{
	struct drm_sched_fence *s = to_drm_sched_fence(uf);
	u32 id = 0;
	int err;

	err = xa_alloc(&job->apple_fw_deps, &id, dma_fence_get(uf),
		       xa_limit_32b, GFP_KERNEL);
	if (err) {
		dma_fence_put(uf);
		return err;
	}

	err = drm_sched_job_add_dependency(&job->base,
					   dma_fence_get(&s->scheduled));
	if (err) {
		xa_erase(&job->apple_fw_deps, id);
		dma_fence_put(uf);
		return err;
	}

	return 0;
}

/**
 * pvr_apple_job_fw_deps() - Resolve firmware-held render dependencies at submit
 * @job: Render job being submitted under &pvr_apple.submit_lock.
 * @deps: Highest still-pending geometry/fragment sequence numbers waited on.
 * @wait_fence: On -%EAGAIN, returns a refcounted dependency finished fence
 *	that the caller must wait on outside &pvr_apple.submit_lock and retry.
 *
 * Never cancels a job unless the GPU itself has faulted (&pvr_apple.fault).
 * An already cleanly signaled hardware parent needs no wait (note: Linux 7.3's
 * dma_fence_signal_timestamp_locked() clears ops to NULL on signal for fences
 * without .release/.wait, such as pvr_apple_fence_ops). Any dependency that
 * cannot be proven safe for a firmware stamp wait (missing or errored parent,
 * refused predecessor, killed entity, unrecognized fence, or sequence outside
 * the current firmware generation) returns -%EAGAIN with @wait_fence set so
 * the caller falls back to a CPU wait on the dependency's finished fence.
 *
 * Return: 0 on success, -%EAGAIN to wait on *@wait_fence on the CPU and retry,
 * or -%ECANCELED if &pvr_apple.fault is set. Never sleeps.
 */
int pvr_apple_job_fw_deps(struct pvr_job *job, struct pvr_apple_fw_deps *deps,
			  struct dma_fence **wait_fence)
{
	struct pvr_apple *apple = to_apple(job->pvr_dev);
	struct dma_fence *f;
	unsigned long index;

	lockdep_assert_held(&apple->submit_lock);
	memset(deps, 0, sizeof(*deps));
	*wait_fence = NULL;

	if (xa_empty(&job->apple_fw_deps))
		return 0;
	if (READ_ONCE(apple->fault))
		return -ECANCELED;

	xa_for_each(&job->apple_fw_deps, index, f) {
		struct drm_sched_fence *s;
		struct dma_fence *parent;
		const struct dma_fence_ops *ops;
		int parent_error;
		u64 context;
		u32 seq, engine;

		if (dma_fence_is_signaled(f))
			continue;

		s = to_drm_sched_fence(f);
		if (!s) {
			*wait_fence = dma_fence_get(f);
			return -EAGAIN;
		}

		rcu_read_lock();
		parent = smp_load_acquire(&s->parent);
		if (!parent) {
			rcu_read_unlock();
			if (READ_ONCE(apple->fault))
				return -ECANCELED;
			*wait_fence = dma_fence_get(f);
			return -EAGAIN;
		}
		if (dma_fence_is_signaled(parent)) {
			smp_rmb(); /* order error read after signaled bit */
			parent_error = READ_ONCE(parent->error);
			rcu_read_unlock();
			if (!parent_error)
				continue;
			if (READ_ONCE(apple->fault))
				return -ECANCELED;
			*wait_fence = dma_fence_get(f);
			return -EAGAIN;
		}
		ops = rcu_dereference(parent->ops);
		if (ops != &pvr_apple_fence_ops) {
			/*
			 * parent may have signaled just before ops was read,
			 * clearing ops to NULL after setting SIGNALED_BIT.
			 */
			if (dma_fence_is_signaled(parent)) {
				smp_rmb();
				parent_error = READ_ONCE(parent->error);
				rcu_read_unlock();
				if (!parent_error)
					continue;
				if (READ_ONCE(apple->fault))
					return -ECANCELED;
			} else {
				rcu_read_unlock();
			}
			*wait_fence = dma_fence_get(f);
			return -EAGAIN;
		}
		context = parent->context;
		seq = (u32)parent->seqno;
		rcu_read_unlock();

		if (context < apple->fence_context ||
		    context >= apple->fence_context + APPLE_ENGINES) {
			*wait_fence = dma_fence_get(f);
			return -EAGAIN;
		}
		engine = context - apple->fence_context;
		if (engine == APPLE_ENGINE_GEOM) {
			if ((s32)(seq - apple->ta_seq) > 0) {
				*wait_fence = dma_fence_get(f);
				return -EAGAIN;
			}
			if (!deps->has_geom || (s32)(seq - deps->geom) > 0) {
				deps->geom = seq;
				deps->has_geom = true;
			}
		} else if (engine == APPLE_ENGINE_FRAG) {
			if ((s32)(seq - apple->frag_seq) > 0) {
				*wait_fence = dma_fence_get(f);
				return -EAGAIN;
			}
			if (!deps->has_frag || (s32)(seq - deps->frag) > 0) {
				deps->frag = seq;
				deps->has_frag = true;
			}
		} else {
			*wait_fence = dma_fence_get(f);
			return -EAGAIN;
		}
	}

	return 0;
}

/**
 * pvr_apple_job_armed() - Record an armed render job for pvr_apple_job_add_deps()
 * @job: The job.
 * @finished: Its scheduler finished fence.
 */
void pvr_apple_job_armed(struct pvr_job *job, struct dma_fence *finished)
{
	struct pvr_apple *apple = to_apple(job->pvr_dev);
	bool joint = apple->chip->joint ? apple->chip->joint(apple) : (apple->chip->scenes > 1);
	struct dma_fence **last, *old;

	job->apple_armed = ktime_get();	/* statistics: pvr_apple_job_ran() */

	if (job->type == DRM_PVR_JOB_TYPE_GEOMETRY)
		last = &apple->last_geom;
	else if (job->type == DRM_PVR_JOB_TYPE_FRAGMENT)
		last = &apple->last_frag;
	else if (job->type == DRM_PVR_JOB_TYPE_COMPUTE)
		last = &apple->last_compute;
	else
		return;
	/* The firmware orders a fragment job after its geometry job itself */
	if (joint && job->type == DRM_PVR_JOB_TYPE_GEOMETRY)
		finished = &job->base.s_fence->scheduled;
	spin_lock_irq(&apple->fence_lock);
	old = *last;
	*last = dma_fence_get(finished);
	if (job->type == DRM_PVR_JOB_TYPE_FRAGMENT) {
		apple->last_frag_vm = job->ctx->vm_ctx;
		if (joint)
			swap(old, apple->prev_frag);
	}
	spin_unlock_irq(&apple->fence_lock);
	dma_fence_put(old);
}

/**
 * pvr_apple_vm_init() - Map the driver's reserved data page into a VM
 * @pvr_dev: Target device.
 * @vm_ctx: New userspace VM context.
 *
 * Every compute job names the driver's terminate and context-store PDS
 * programs and the flush scratch address; they live in the data page at
 * %PVR_APPLE_GPU_DATA, outside the userspace heaps. Fragment jobs also write
 * (without data) to GPU VA 0 at the end of a render, which iPadOS keeps
 * mapped (its code heap starts there); back it with a zeroed page.
 */
int pvr_apple_vm_init(struct pvr_device *pvr_dev, struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	int err;

	err = pvr_vm_map_reserved(vm_ctx, apple->data.obj, PVR_APPLE_GPU_DATA,
				  PVR_APPLE_GPU_DATA_SIZE);
	if (!err)
		err = pvr_vm_map_reserved(vm_ctx, apple->zero_obj, 0, PVR_DEVICE_PAGE_SIZE);
	if (!err && apple->chip->vm_init)
		err = apple->chip->vm_init(apple, vm_ctx);
	return err;
}

/*
 * Hand the firmware fresh init data: empty rings, GPU context 0 on the kernel
 * VM. Every stamp starts at 0 again, so do the sequence numbers. The firmware
 * has just booted.
 */
static int pvr_apple_fw_start(struct pvr_apple *apple)
{
	unsigned int i;

	apple->vm_root = pvr_vm_get_page_table_root_addr(apple->pvr_dev->kernel_vm_ctx);
	apple->last_seq = 0;
	for (i = 0; i < APPLE_ENGINES; i++)
		WRITE_ONCE(apple->wb_seq[i], 0);
	apple->ta_seq = 0;
	apple->frag_seq = 0;
	apple->frag_events = 0;
	apple->geom_pending = 0;
	apple->geom_vm_root = 0;
	wake_up_all(&apple->geom_done_wq);
	apple->fault_reported = false;
	WRITE_ONCE(apple->fault, false);
	return apple->chip->start(apple);
}

/*
 * Shut the firmware down and power the GPU off through state 0. A wedged or
 * crashed firmware may not answer: go on regardless.
 */
static void pvr_apple_fw_stop(struct pvr_apple *apple)
{
	lockdep_assert_held(&apple->submit_lock);
	if (!apple->booted)
		return;
	apple->chip->stop(apple, true);
	apple->booted = false;
	WRITE_ONCE(apple->fw_events_active, false);
}

/* Boot the firmware from the kept image with fresh init data, as at probe. */
static int pvr_apple_fw_restart(struct pvr_apple *apple)
{
	int err;

	lockdep_assert_held(&apple->submit_lock);
	if (READ_ONCE(apple->stopping))
		return -ENODEV;
	apple->chip->restore_image(apple);
	err = pvr_apple_boot(apple);
	if (!err)
		err = pvr_apple_fw_start(apple);
	return err;
}

int pvr_apple_fw_init(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	int err;

	err = pvr_apple_gpu_pages_init(apple);
	if (err)
		return err;
	err = pvr_apple_fw_start(apple);
	if (err) {
		if (apple->chip->fini)
			apple->chip->fini(apple);
		pvr_apple_gpu_pages_fini(apple);
		return err;
	}
	pvr_apple_devfreq_start(apple);
	apple->fw_ready = true;
	return 0;
}

/**
 * pvr_apple_reset() - Restart the GFX firmware after a job hung
 * @pvr_dev: Target device.
 *
 * Every job in flight ends with -ETIMEDOUT, the hung one and those queued
 * behind it on the firmware's rings, so that nothing waits on the GPU
 * forever. The firmware is shut down, the GPU powered off through state 0,
 * and both started again from the kept firmware image with fresh init data,
 * as at probe. The driver's GPU pages stay: userspace VMs map the data page.
 *
 * Return: 0 once the GPU runs again, or a negative error; then it stays off.
 */
int pvr_apple_reset(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	struct device *dev = apple_dev(apple);
	int err;

	/*
	 * No clock changes while the GPU is stopped and powered off, as before
	 * a runtime suspend (pvr_apple_power_off()); the next job's
	 * pvr_apple_prepare_job() resumes them. Not under submit_lock: devfreq
	 * has its own lock order.
	 */
	pvr_apple_devfreq_suspend(apple);
	mutex_lock(&apple->submit_lock);
	dev_warn(dev, "resetting the GPU\n");
	/* Jobs still in the schedulers keep their order, as in pvr_apple_suspend() */
	pvr_apple_cancel_fences(apple, -ETIMEDOUT);
	spin_lock_irq(&apple->fence_lock);
	apple->busy_since = 0;
	spin_unlock_irq(&apple->fence_lock);

	pvr_apple_fw_stop(apple);
	/*
	 * A chip whose core keeps state while its power domain is on: take
	 * the domain off through runtime PM and leave it off for a while. The
	 * next job starts the firmware (pvr_apple_power_on()). If another job
	 * holds the GPU powered at this moment, the domain stays on and the
	 * firmware is started here.
	 */
	if (apple->chip->gate_off_ms) {
		mutex_unlock(&apple->submit_lock);
		if (pm_runtime_suspend(dev) >= 0) {
			msleep(apple->chip->gate_off_ms);
			return 0;
		}
		mutex_lock(&apple->submit_lock);
	}
	err = READ_ONCE(apple->stopping) ? -ENODEV :
		apple->booted ? 0 : pvr_apple_fw_restart(apple);
	mutex_unlock(&apple->submit_lock);
	if (err)
		dev_err(dev, "GPU reset failed: %d\n", err);
	else
		pvr_apple_devfreq_resume(apple);
	return err;
}

/**
 * pvr_apple_suspend() - Stop the GPU for system sleep
 * @pvr_dev: Target device.
 *
 * The firmware keeps its state only while the GPU is powered, and the GPU
 * power domain goes off in sleep. Retire every job (userspace and the job
 * scheduler are frozen by now), then shut the firmware down and power the
 * GPU off through state 0, as before a reset. Nothing the firmware held
 * needs saving: pvr_apple_resume() hands it fresh init data, and each job
 * carries the rest.
 *
 * Return: 0. A GPU that does not retire its jobs is stopped regardless and
 * those jobs end with -ETIMEDOUT.
 */
int pvr_apple_suspend(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	struct device *dev = apple_dev(apple);
	unsigned int n;
	int err;

	/*
	 * Runtime-suspended: nothing runs and the firmware is off, so there is
	 * nothing to stop. The PM core holds a runtime reference across sleep,
	 * so pvr_apple_resume() sees the same status and leaves it off too.
	 */
	if (pm_runtime_status_suspended(dev))
		return 0;

	pvr_apple_devfreq_suspend(apple);

	mutex_lock(&apple->submit_lock);
	err = pvr_apple_wait_idle(apple, 5000000);
	mutex_unlock(&apple->submit_lock);
	if (err)
		dev_err(dev, "GPU did not retire its jobs before sleep\n");
	/* Signal what retired, then end anything left */
	mod_delayed_work(system_highpri_wq, &apple->poll_work, 0);
	flush_delayed_work(&apple->poll_work);

	mutex_lock(&apple->submit_lock);
	n = pvr_apple_cancel_fences(apple, -ETIMEDOUT);
	if (n)
		dev_warn(dev, "%u GPU jobs ended unfinished before sleep\n", n);
	/*
	 * The schedulers may hold jobs back until after sleep, a fragment job
	 * whose geometry job is lost now among them: later jobs stay ordered
	 * after those (no pvr_apple_forget_scenes()), or a new geometry job
	 * would run next to a waiting one and take its fragment job.
	 */
	spin_lock_irq(&apple->fence_lock);
	apple->busy_since = 0;
	spin_unlock_irq(&apple->fence_lock);
	pvr_apple_fw_stop(apple);
	mutex_unlock(&apple->submit_lock);

	cancel_delayed_work_sync(&apple->poll_work);
	hrtimer_cancel(&apple->poll_timer);
	return 0;
}

/**
 * pvr_apple_resume() - Start the GPU again after system sleep
 * @pvr_dev: Target device.
 *
 * Boot the firmware from the kept image with fresh init data, as at probe.
 * If the GPU was runtime-suspended before sleep, it stays off until the next
 * job powers it on.
 *
 * Return: 0 once the GPU runs again, or a negative error. The GPU then stays
 * off until a job times out and pvr_apple_reset() boots it again.
 */
int pvr_apple_resume(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	int err;

	/* Runtime-suspended before sleep: the next job starts it. */
	if (pm_runtime_status_suspended(apple_dev(apple)))
		return 0;

	mutex_lock(&apple->submit_lock);
	err = pvr_apple_fw_restart(apple);
	mutex_unlock(&apple->submit_lock);
	if (err)
		dev_err(apple_dev(apple), "GPU did not start after sleep: %d\n", err);
	else
		pvr_apple_devfreq_resume(apple);
	return err;
}

/**
 * pvr_apple_pm_pages() - The parameter-manager pages every free list hands out
 * @pvr_dev: Target device.
 * @size: Bytes a free list needs.
 *
 * The firmware runs one geometry scene at a time, and the kernel serialises
 * them across all clients (pvr_apple_job_add_deps()), so the free list of
 * every Vulkan device can point at the same pages instead of pinning its own
 * (32 MiB each from Mesa: 36 MB per GPU client, 2026-11-03).
 *
 * The pages are as many as the chip's largest list in Mesa: a device's smaller
 * lists, created first, must not size them, and a larger one gets its own.
 *
 * Return: a new reference to the shared pages, ERR_PTR(-E2BIG) if a list
 * needs more than they hold (it then gets its own), or another ERR_PTR().
 */
#define APPLE_PM_PAGES_SIZE	SZ_32M

struct pvr_gem_object *pvr_apple_pm_pages(struct pvr_device *pvr_dev, size_t size)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	size_t shared = apple->chip->pm_pages_size ?: APPLE_PM_PAGES_SIZE;
	struct pvr_gem_object *obj;

	mutex_lock(&apple->pm_lock);
	if (!apple->pm_pages) {
		obj = pvr_gem_object_create(pvr_dev, max(size, shared),
					    PVR_BO_FW_FLAGS_DEVICE_CACHED);
		if (IS_ERR(obj)) {
			mutex_unlock(&apple->pm_lock);
			return obj;
		}
		apple->pm_pages = obj;
	}
	obj = apple->pm_pages;
	if (pvr_gem_object_size(obj) < size)
		obj = ERR_PTR(-E2BIG);
	else
		drm_gem_object_get(gem_from_pvr_gem(obj));
	mutex_unlock(&apple->pm_lock);
	return obj;
}

/*
 * Shutdown is terminal: wait at most one second for a submitter and at most
 * one second total for all engines. Chip stop has bounded hardware/RTKit
 * polls (A9: 200 ms; A10: 100 ms plus two 1 s ACKs). Never flush the job
 * scheduler here: it may be waiting on a job that the GPU cannot finish.
 */
void pvr_apple_shutdown(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	struct device *dev = apple_dev(apple);
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);
	int engine, err = 0;

	WRITE_ONCE(apple->stopping, true);
	while (!mutex_trylock(&apple->submit_lock)) {
		if (time_after_eq(jiffies, deadline)) {
			dev_err(dev, "shutdown: submitter did not stop within 1 s; continuing\n");
			pvr_apple_cancel_fences(apple, -ESHUTDOWN);
			return;
		}
		usleep_range(1000, 2000);
	}
	deadline = jiffies + msecs_to_jiffies(1000);
	if (apple->booted) {
		for (engine = 0; engine < APPLE_ENGINES && !err; engine++) {
			unsigned int remaining;

			if (time_after_eq(jiffies, deadline)) {
				err = -ETIMEDOUT;
				break;
			}
			remaining = jiffies_to_usecs(deadline - jiffies);
			err = pvr_apple_wait_engine(apple, engine,
						   pvr_apple_engine_last(apple, engine), remaining);
		}
		apple->chip->stop(apple, false);
		apple->booted = false;
		WRITE_ONCE(apple->fw_events_active, false);
		apple->chip->idle(apple);
	}
	mutex_unlock(&apple->submit_lock);
	pvr_apple_cancel_fences(apple, -ESHUTDOWN);
	if (err)
		dev_warn(dev, "shutdown: GPU jobs timed out; firmware forced off\n");
	/* No resume, including for a firmware that has never run. */
	/* device_shutdown() pins runtime PM before invoking this callback. */
	pm_runtime_put_noidle(dev);
	err = __pm_runtime_suspend(dev, RPM_ASYNC | RPM_NOWAIT);
	pm_runtime_get_noresume(dev);
	if (err < 0)
		dev_warn(dev, "shutdown: runtime suspend returned %d; continuing\n", err);
	else
		dev_info(dev, "shutdown: Apple GPU firmware stopped, runtime suspend requested\n");
}

void pvr_apple_fw_fini(struct pvr_device *pvr_dev)
{
	struct pvr_apple *apple = to_apple(pvr_dev);

	/* Stop the DMA writer while every firmware page is still owned. */
	mutex_lock(&apple->submit_lock);
	pvr_apple_fw_stop(apple);
	apple->fw_ready = false;
	mutex_unlock(&apple->submit_lock);
	hrtimer_cancel(&apple->poll_timer);
	cancel_delayed_work_sync(&apple->poll_work);
	pvr_apple_forget_scenes(apple);
	pvr_apple_cancel_fences(apple, -ENODEV);
	/* the interrupt is off now; a check its thread runs reads the rings */
	if (apple->chip->irq_thread && apple->fw_irq) {
		synchronize_irq(apple->fw_irq);
		hrtimer_cancel(&apple->poll_timer);
		cancel_delayed_work_sync(&apple->poll_work);
	}
	pvr_apple_gpu_pages_fini(apple);
	if (apple->pm_pages) {
		/* free lists still holding the pages keep their own references */
		pvr_gem_object_put(apple->pm_pages);
		apple->pm_pages = NULL;
	}
	if (apple->chip->fini)
		apple->chip->fini(apple);
}

/*
 * Static device information. Apple's firmware carries no IMG header, so the
 * values come from the hardware (CORE_ID: 6 clusters) and the Rogue lineage.
 */
void pvr_apple_device_info_init(struct pvr_device *pvr_dev)
{
	pvr_dev->features.has_compute = true;
	pvr_dev->features.has_cdm_control_stream_format = true;
	pvr_dev->features.cdm_control_stream_format = 1;
	pvr_dev->features.has_num_clusters = true;
	/*
	 * The A7 (S5L8960X, BVNC 1.70.4.3) has 4 clusters (CORE_ID); with 6,
	 * the GPU info reported 2 phantoms and Mesa's Rogue render path, which
	 * expects one on a 4-cluster core, refused to record a draw. The A10X
	 * (T8011, 13.7.12.2) has 12: Mesa takes three phantoms from that, one
	 * per pipe of its G9G firmware.
	 */
	switch (pvr_gpu_id_to_packed_bvnc(&pvr_dev->gpu_id)) {
	case PVR_PACKED_BVNC(1, 70, 4, 3):	/* A7 */
	case PVR_PACKED_BVNC(3, 10, 4, 5):	/* A8 */
		pvr_dev->features.num_clusters = 4;
		break;
	case PVR_PACKED_BVNC(7, 5, 8, 3):	/* A8X */
		pvr_dev->features.num_clusters = 8;
		break;
	case PVR_PACKED_BVNC(9, 13, 12, 1):	/* A9X */
	case PVR_PACKED_BVNC(13, 7, 12, 2):	/* A10X */
		pvr_dev->features.num_clusters = 12;
		break;
	default:
		pvr_dev->features.num_clusters = 6;
		break;
	}
	pvr_dev->features.has_phys_bus_width = true;
	pvr_dev->features.phys_bus_width = 40;
	pvr_dev->features.has_virtual_address_space_bits = true;
	pvr_dev->features.virtual_address_space_bits = 40;	/* page tables; data paths: 38 bits */
	pvr_dev->features.has_tile_size_x = true;
	pvr_dev->features.tile_size_x = 32;
	pvr_dev->features.has_tile_size_y = true;
	pvr_dev->features.tile_size_y = 32;
	/* TE_AA as the iOS 10 kext sets it: 1, 5, 7 for 2, 4, 8 samples */
	pvr_dev->features.has_isp_samples_per_pixel = true;
	pvr_dev->features.isp_samples_per_pixel =
		pvr_gpu_id_to_packed_bvnc(&pvr_dev->gpu_id) ==
		PVR_PACKED_BVNC(14, 10, 6, 2) ? 4 : 2;
}

/**
 * pvr_apple_read_gpu_id() - Read the GPU ID the chip's own way
 * @pvr_dev: Target device, powered.
 * @gpu_id: Where the ID goes.
 *
 * Return: 0, -%ENOENT for a chip whose ID is read from the Rogue registers
 * as on any Rogue core, or another negative error.
 */
int pvr_apple_read_gpu_id(struct pvr_device *pvr_dev, struct pvr_gpu_id *gpu_id)
{
	const struct pvr_apple_chip *chip = pvr_dev->device_data->apple_chip;

	if (!pvr_device_is_apple(pvr_dev) || !chip->read_gpu_id)
		return -ENOENT;
	return chip->read_gpu_id(to_apple(pvr_dev), gpu_id);
}

/**
 * pvr_apple_chip_heaps() - The chip's own userspace heaps
 * @pvr_dev: Target device.
 *
 * Return: the chip's heap table, or %NULL for powervr's Apple heaps.
 */
const struct drm_pvr_heap *pvr_apple_chip_heaps(const struct pvr_device *pvr_dev)
{
	return pvr_dev->device_data->apple_chip->heaps;
}

/**
 * pvr_apple_takes_jobs() - Whether the chip's firmware is given jobs
 * @pvr_dev: Target device.
 *
 * Return: %false for a chip whose firmware is started and stopped, but whose
 * commands are not written yet: it gets no contexts.
 */
bool pvr_apple_takes_jobs(struct pvr_device *pvr_dev)
{
	const struct pvr_apple_chip *chip = pvr_dev->device_data->apple_chip;

	return chip->write_compute || chip->submit;
}

/**
 * pvr_apple_free_list_has_pages() - Whether a free list holds parameter-manager pages
 * @pvr_dev: Target device.
 *
 * Return: %false on a chip that allocates those pages itself, for each VM: a
 * free list then only says how many a render may take.
 */
bool pvr_apple_free_list_has_pages(struct pvr_device *pvr_dev)
{
	return !pvr_dev->device_data->apple_chip->own_pm_pages;
}

/**
 * pvr_apple_cmd_stream() - How a render job's command stream is decoded
 * @pvr_dev: Target device.
 * @type: %DRM_PVR_JOB_TYPE_GEOMETRY, %DRM_PVR_JOB_TYPE_FRAGMENT or
 *	%DRM_PVR_JOB_TYPE_COMPUTE.
 *
 * Return: the chip's stream definition: the Rogue command plus the registers
 * its firmware takes beyond it.
 */
const struct pvr_stream_cmd_defs *pvr_apple_cmd_stream(struct pvr_device *pvr_dev,
						       enum drm_pvr_job_type type)
{
	const struct pvr_apple_chip *chip = pvr_dev->device_data->apple_chip;

	if (type == DRM_PVR_JOB_TYPE_COMPUTE)
		return chip->compute_stream ?: &pvr_cmd_compute_stream;
	return type == DRM_PVR_JOB_TYPE_GEOMETRY ? chip->geom_stream : chip->frag_stream;
}

/**
 * pvr_apple_stream_musthave() - Required register extension for a chip's stream
 * @pvr_dev: Target device.
 * @type: Geometry or fragment stream type.
 * @ext_type: Extension header type to which the returned mask applies.
 *
 * Return: the chip's required register bits, or zero for other stream types.
 */
u32 pvr_apple_stream_musthave(struct pvr_device *pvr_dev, enum pvr_stream_type type,
			      u32 *ext_type)
{
	const struct pvr_apple_chip *chip = pvr_dev->device_data->apple_chip;

	if (type == PVR_STREAM_TYPE_GEOM) {
		*ext_type = chip->geom_ext_type;
		return chip->geom_ext_mask;
	}
	if (type == PVR_STREAM_TYPE_FRAG) {
		*ext_type = chip->frag_ext_type;
		return chip->frag_ext_mask;
	}

	*ext_type = 0;
	return 0;
}

/* Reclaim cannot wait behind a chip submission or firmware restart. */
enum pvr_apple_evict pvr_apple_vm_evictable(struct pvr_device *pvr_dev,
					    struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple *apple = to_apple(pvr_dev);
	enum pvr_apple_evict allowed = PVR_APPLE_EVICT_NONE;

	if (!apple->chip->vm_evictable || !mutex_trylock(&apple->submit_lock))
		return allowed;
	allowed = apple->chip->vm_evictable(apple, vm_ctx);
	mutex_unlock(&apple->submit_lock);
	return allowed;
}

/* IOCTL context, before VM locks, reservation locking or scheduler arming. */
int pvr_apple_job_prepare_resources(struct pvr_job *job)
{
	struct pvr_apple *apple = to_apple(job->pvr_dev);
	ktime_t start = ktime_get();
	int err;

	if (!apple->chip->prepare_job)
		return 0;
	err = apple->chip->prepare_job(apple, job);
	spin_lock_irq(&apple->fence_lock);
	pvr_apple_stat_add(&apple->prepare_us, ktime_us_delta(ktime_get(), start));
	spin_unlock_irq(&apple->fence_lock);
	return err;
}

/**
 * pvr_apple_ioctl_time() - Account an ioctl's time (statistics only)
 * @pvr_dev: Target device.
 * @ioctl: Which one.
 * @start: When it began.
 */
void pvr_apple_ioctl_time(struct pvr_device *pvr_dev, enum pvr_apple_ioctl ioctl, ktime_t start)
{
	struct pvr_apple *apple = pvr_dev->apple;
	unsigned long flags;

	if (!apple || ioctl >= APPLE_IOCTLS)
		return;
	spin_lock_irqsave(&apple->fence_lock, flags);
	pvr_apple_stat_add(&apple->ioctl_us[ioctl], ktime_us_delta(ktime_get(), start));
	spin_unlock_irqrestore(&apple->fence_lock, flags);
}
