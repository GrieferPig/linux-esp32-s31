// SPDX-License-Identifier: GPL-2.0-only
/*
 * Proportional-integral die control for the Apple A6. The A6 uses Orchard
 * targets and the D101 loop's fixed-point gains and CPU actuator:
 *
 *   e = hottest - target                      (hundredths of a degree)
 *   I = clamp(I + kits * e, 0, 2^32)
 *   u = clamp(kp * e + I, 0, 2^32)
 *
 * Apply the highest OPP at or below fmin + (fmax - fmin) * (1 - u/2^32),
 * subject also to the daemon's frequency limit while its heartbeat is live.
 */

#include <linux/cpufreq.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "apple-s5l8950x-thermal.h"

#define DTC_MAX_SENSORS		8
/* No alarm interrupt: how often the idle loop looks at the sensors */
#define DTC_IDLE_POLL_MS	250
#define DTC_PCT_NONE		101
#define DTC_MIN_TIMEOUT_MS	15000
#define DTC_FULL		(1LL << 32)
#define DTC_ONE			0x10000U	/* 1.0 in 16.16 */

/* Orchard defaults for A6 boards without explicit tuning. */
#define DTC_DEFAULT_TARGET	85000		/* alarm-temp, millidegrees */
#define DTC_DEFAULT_RELEASE	75000		/* loop-release-temp */
#define DTC_DEFAULT_INTERVAL	10		/* loop-interval, ms */
#define DTC_DEFAULT_KP		0x80000		/* loop-kp, 16.16 */
#define DTC_DEFAULT_KITS	0x10000		/* loop-kits, 16.16 */

struct apple_dtc {
	struct device *dev;
	struct apple_die_bank *sensor[DTC_MAX_SENSORS];
	unsigned int nsensors;

	/* DT temperatures in millidegrees C and gains in 16.16 fixed point */
	s32 alarm_mc;
	s32 release_mc;
	u32 failsafe_target_mc;
	u32 kp;
	u32 kits;
	unsigned int interval_ms;

	struct workqueue_struct *wq;
	struct delayed_work work;
	struct mutex lock;	/* serializes the loop, heartbeat and userspace limits */
	struct delayed_work watchdog;
	ktime_t deadline;	/* CLOCK_BOOTTIME, includes suspend */
	u32 heartbeat_ms;	/* zero until armed, or after expiry */
	bool failsafe;
	u32 ext_cpu_pct;
	u32 ext_gpu_pct;
	s32 ext_die_target_mc;	/* alarm when there is no reduction */
	bool stopping;
	bool active;
	bool sensors_valid;

	s32 temp[DTC_MAX_SENSORS];
	s32 hottest;
	s64 integral;		/* 0..2^32 */
	s64 effort;		/* u, 0..2^32 */
	u32 eff;		/* u >> 8, 0..2^24 */

	/* IOReport "DieTempControl" */
	u64 starts;
	u64 actions;
	u64 ticks;
	ktime_t last_tick;
	s64 cadence_us;
	s64 cadence_max_us;

	/* CPU: a frequency ceiling on one cpufreq policy */
	struct freq_qos_request cpu_req;
	unsigned int *cpu_freqs;	/* kHz, ascending */
	unsigned int cpu_nfreqs;
	u32 cpu_limit;		/* 100 * Q16 factor, preserving exact percentages */
	unsigned int cpu_cap;		/* kHz, 0 = none */
};

static s32 dtc_target_mc(struct apple_dtc *dtc)
{
	return dtc->failsafe ? dtc->failsafe_target_mc : dtc->ext_die_target_mc;
}

static int dtc_read_hottest(struct apple_dtc *dtc, s32 *hottest)
{
	unsigned int i;
	int mc, ret;

	*hottest = S32_MIN;
	for (i = 0; i < dtc->nsensors; i++) {
		ret = apple_die_bank_read(dtc->sensor[i], &mc);
		if (ret)
			return ret;
		dtc->temp[i] = mc / 10;
		*hottest = max(*hottest, dtc->temp[i]);
	}
	return 0;
}

/* The highest CPU operating point at or below the linear ceiling */
static unsigned int dtc_cpu_cap(struct apple_dtc *dtc, u32 limit)
{
	unsigned int fmin = dtc->cpu_freqs[0];
	unsigned int fmax = dtc->cpu_freqs[dtc->cpu_nfreqs - 1];
	unsigned int ceiling, cap = fmin;
	unsigned int i;

	if (limit >= 100 * DTC_ONE)
		return 0;

	ceiling = fmin + div_u64((u64)(fmax - fmin) * limit, 100 * DTC_ONE);
	for (i = 0; i < dtc->cpu_nfreqs; i++)
		if (dtc->cpu_freqs[i] <= ceiling)
			cap = dtc->cpu_freqs[i];
	return cap;
}

static void dtc_apply(struct apple_dtc *dtc)
{
	u32 limit = 100 * (DTC_ONE - (dtc->eff >> 8));
	unsigned int cap;

	if (!dtc->failsafe)
		limit = min(limit, dtc->ext_cpu_pct * DTC_ONE);
	if (!dtc->sensors_valid)
		limit = 0;
	if (limit == dtc->cpu_limit)
		return;
	cap = dtc_cpu_cap(dtc, limit);
	if (cap != dtc->cpu_cap) {
		if (freq_qos_update_request(&dtc->cpu_req,
					    cap ?: FREQ_QOS_MAX_DEFAULT_VALUE) < 0)
			return;
		dtc->cpu_cap = cap;
		dtc->actions++;
	}
	dtc->cpu_limit = limit;
}

/* Called with lock held. A late writer also observes the expired lease. */
static void dtc_check_heartbeat(struct apple_dtc *dtc)
{
	if (!dtc->heartbeat_ms || ktime_before(ktime_get_boottime(), dtc->deadline))
		return;

	dtc->heartbeat_ms = 0;
	dtc->ext_cpu_pct = DTC_PCT_NONE;
	dtc->ext_gpu_pct = DTC_PCT_NONE;
	dtc->ext_die_target_mc = dtc->alarm_mc;
	dtc->failsafe = true;
	dtc_apply(dtc);
	dev_warn(dtc->dev, "heartbeat expired, using die target %u mC\n",
		 dtc->failsafe_target_mc);
}

static void dtc_arm_watchdog(struct apple_dtc *dtc)
{
	s64 ms = ktime_ms_delta(dtc->deadline, ktime_get_boottime());

	/* msecs_to_jiffies() treats values above INT_MAX as infinite. */
	mod_delayed_work(dtc->wq, &dtc->watchdog,
			 msecs_to_jiffies(clamp_t(s64, ms + 1, 1, INT_MAX)));
}

static void dtc_watchdog(struct work_struct *work)
{
	struct apple_dtc *dtc = container_of(to_delayed_work(work),
					     struct apple_dtc, watchdog);

	guard(mutex)(&dtc->lock);
	if (dtc->stopping)
		return;

	dtc_check_heartbeat(dtc);
	if (dtc->heartbeat_ms)
		dtc_arm_watchdog(dtc);
}

/* One loop iteration */
static void dtc_tick(struct apple_dtc *dtc, s32 hottest)
{
	s64 e = (s64)hottest - dtc_target_mc(dtc) / 10;
	s64 integral, u;
	ktime_t now = ktime_get();

	if (dtc->ticks) {
		dtc->cadence_us = ktime_us_delta(now, dtc->last_tick);
		dtc->cadence_max_us = max(dtc->cadence_max_us, dtc->cadence_us);
	}
	dtc->last_tick = now;
	dtc->ticks++;

	integral = clamp_t(s64, dtc->integral + (s64)dtc->kits * e, 0, DTC_FULL);
	u = clamp_t(s64, (s64)dtc->kp * e + integral, 0, DTC_FULL);

	dtc->hottest = hottest;
	dtc->integral = integral;
	dtc->effort = u;
	dtc->eff = u >> 8;
}

static void dtc_work(struct work_struct *work)
{
	struct apple_dtc *dtc = container_of(to_delayed_work(work),
					     struct apple_dtc, work);
	unsigned int next_ms;
	s32 hottest;

	mutex_lock(&dtc->lock);
	if (dtc->stopping)
		goto out;

	dtc_check_heartbeat(dtc);
	dtc->sensors_valid = !dtc_read_hottest(dtc, &hottest);
	if (!dtc->sensors_valid) {
		/* Keep the minimum OPP until both banks can be sampled. */
		next_ms = dtc->interval_ms;
		goto queue;
	}
	dtc->hottest = hottest;

	if (!dtc->active) {
		/* The alarm: any sensor at the target starts the loop */
		if (hottest < dtc_target_mc(dtc) / 10) {
			dtc->hottest = hottest;
			next_ms = DTC_IDLE_POLL_MS;
			goto queue;
		}
		dtc->active = true;
		dtc->starts++;
		dtc->ticks = 0;
		dtc->cadence_us = 0;
	}

	dtc_tick(dtc, hottest);

	if (dtc->eff || dtc->integral || hottest >= dtc->release_mc / 10) {
		next_ms = dtc->interval_ms;
	} else {
		/* Idle until a sensor reaches the target again */
		dtc->active = false;
		next_ms = DTC_IDLE_POLL_MS;
	}

queue:
	dtc_apply(dtc);
	/* Relative to the end of the iteration, as iOS re-arms its timer */
	queue_delayed_work(dtc->wq, &dtc->work, msecs_to_jiffies(next_ms));
out:
	mutex_unlock(&dtc->lock);
}

static u32 *dtc_pct_limit(struct apple_dtc *dtc, struct device_attribute *attr);

static ssize_t ext_pct_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	guard(mutex)(&dtc->lock);
	return sysfs_emit(buf, "%u\n", *dtc_pct_limit(dtc, attr));
}

static ssize_t ext_pct_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);
	u32 pct;
	int ret;

	ret = kstrtou32(buf, 10, &pct);
	if (ret)
		return ret;
	if (pct > DTC_PCT_NONE)
		return -ERANGE;

	guard(mutex)(&dtc->lock);
	dtc_check_heartbeat(dtc);
	*dtc_pct_limit(dtc, attr) = pct;
	dtc_apply(dtc);
	return count;
}
static DEVICE_ATTR(ext_cpu_pct, 0644, ext_pct_show, ext_pct_store);
static DEVICE_ATTR(ext_gpu_pct, 0644, ext_pct_show, ext_pct_store);

static u32 *dtc_pct_limit(struct apple_dtc *dtc, struct device_attribute *attr)
{
	return attr == &dev_attr_ext_cpu_pct ? &dtc->ext_cpu_pct : &dtc->ext_gpu_pct;
}

static ssize_t ext_die_target_mc_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	guard(mutex)(&dtc->lock);
	return sysfs_emit(buf, "%d\n", dtc->ext_die_target_mc);
}

static ssize_t ext_die_target_mc_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);
	s32 target;
	int ret;

	ret = kstrtos32(buf, 10, &target);
	if (ret)
		return ret;

	guard(mutex)(&dtc->lock);
	dtc_check_heartbeat(dtc);
	/* 0, or the percent attributes' "none" value 101, clears the reduction. */
	if (!target || target == DTC_PCT_NONE)
		target = dtc->alarm_mc;
	target = clamp(target, dtc->release_mc, dtc->alarm_mc);
	if (target != dtc->ext_die_target_mc) {
		dtc->ext_die_target_mc = target;
		if (!dtc->active && !dtc->failsafe)
			mod_delayed_work(dtc->wq, &dtc->work, 0);
	}
	return count;
}
static DEVICE_ATTR_RW(ext_die_target_mc);

static ssize_t heartbeat_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	guard(mutex)(&dtc->lock);
	return sysfs_emit(buf, "%u\n", dtc->heartbeat_ms);
}

static ssize_t heartbeat_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);
	u32 period;
	int ret;

	ret = kstrtou32(buf, 10, &period);
	if (ret)
		return ret;
	if (!period)
		return -EINVAL;

	guard(mutex)(&dtc->lock);
	dtc_check_heartbeat(dtc);
	if (dtc->failsafe) {
		if (!dtc->active)
			mod_delayed_work(dtc->wq, &dtc->work, 0);
		dtc->failsafe = false;
		dtc_apply(dtc);
	}
	dtc->heartbeat_ms = period;
	dtc->deadline = ktime_add_ms(ktime_get_boottime(),
				     max_t(u64, 3ULL * period, DTC_MIN_TIMEOUT_MS));
	dtc_arm_watchdog(dtc);
	return count;
}
static DEVICE_ATTR_RW(heartbeat);

static ssize_t failsafe_target_mc_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", dtc->failsafe_target_mc);
}
static DEVICE_ATTR_RO(failsafe_target_mc);

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	guard(mutex)(&dtc->lock);
	return sysfs_emit(buf, "active=%u sensors=%u hottest_mc=%d target_mc=%d "
			  "sensors_valid=%u eff=%u cpu_cap_khz=%u gpu_cap_khz=0 "
			  "heartbeat_ms=%u failsafe=%u starts=%llu actions=%llu ticks=%llu\n",
			  dtc->active, dtc->nsensors, dtc->hottest * 10, dtc_target_mc(dtc),
			  dtc->sensors_valid, dtc->eff, dtc->cpu_cap,
			  dtc->heartbeat_ms, dtc->failsafe, dtc->starts, dtc->actions, dtc->ticks);
}
static DEVICE_ATTR_RO(status);

static struct attribute *apple_dtc_attrs[] = {
	&dev_attr_ext_cpu_pct.attr,
	&dev_attr_ext_gpu_pct.attr,
	&dev_attr_ext_die_target_mc.attr,
	&dev_attr_heartbeat.attr,
	&dev_attr_failsafe_target_mc.attr,
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(apple_dtc);

static void dtc_stop(void *data)
{
	struct apple_dtc *dtc = data;

	mutex_lock(&dtc->lock);
	dtc->stopping = true;
	mutex_unlock(&dtc->lock);
	cancel_delayed_work_sync(&dtc->watchdog);
	cancel_delayed_work_sync(&dtc->work);
	destroy_workqueue(dtc->wq);
}

static int dtc_get_sensors(struct apple_dtc *dtc)
{
	struct device_node *np = dtc->dev->of_node;
	int i, n;

	n = of_count_phandle_with_args(np, "thermal-sensors",
				       "#thermal-sensor-cells");
	if (n <= 0 || n > DTC_MAX_SENSORS)
		return dev_err_probe(dtc->dev, -EINVAL,
				     "need 1 to %d thermal-sensors\n",
				     DTC_MAX_SENSORS);

	for (i = 0; i < n; i++) {
		struct of_phandle_args args;
		struct apple_die_bank *s;
		int ret;

		ret = of_parse_phandle_with_args(np, "thermal-sensors",
						 "#thermal-sensor-cells", i,
						 &args);
		if (ret)
			return ret;
		s = apple_die_bank_get(dtc->dev, &args);
		of_node_put(args.np);
		if (IS_ERR(s))
			return dev_err_probe(dtc->dev, PTR_ERR(s),
					     "sensor %d\n", i);
		dtc->sensor[i] = s;
	}
	dtc->nsensors = n;

	return 0;
}

static void dtc_cpu_remove(void *data)
{
	struct apple_dtc *dtc = data;

	freq_qos_remove_request(&dtc->cpu_req);
}

static int dtc_get_cpu(struct apple_dtc *dtc)
{
	struct device *dev = dtc->dev;
	struct cpufreq_frequency_table *pos;
	struct cpufreq_policy *policy;
	struct device_node *cpu_np;
	unsigned int n = 0;
	int cpu, ret;

	cpu_np = of_parse_phandle(dev->of_node, "apple,cpu", 0);
	if (!cpu_np)
		return -EINVAL;
	cpu = of_cpu_node_to_id(cpu_np);
	of_node_put(cpu_np);
	if (cpu < 0)
		return dev_err_probe(dev, cpu, "invalid apple,cpu\n");

	policy = cpufreq_cpu_get(cpu);
	if (!policy)
		return dev_err_probe(dev, -EPROBE_DEFER, "no cpufreq policy\n");

	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		n++;
	if (!n) {
		cpufreq_cpu_put(policy);
		return dev_err_probe(dev, -ENODEV, "no CPU frequencies\n");
	}

	dtc->cpu_freqs = devm_kcalloc(dev, n, sizeof(*dtc->cpu_freqs),
				      GFP_KERNEL);
	if (!dtc->cpu_freqs) {
		cpufreq_cpu_put(policy);
		return -ENOMEM;
	}

	/* Sorted, as PMGR's state table is from slowest to fastest */
	cpufreq_for_each_valid_entry(pos, policy->freq_table) {
		unsigned int f = pos->frequency, i = dtc->cpu_nfreqs;

		while (i && dtc->cpu_freqs[i - 1] > f) {
			dtc->cpu_freqs[i] = dtc->cpu_freqs[i - 1];
			i--;
		}
		dtc->cpu_freqs[i] = f;
		dtc->cpu_nfreqs++;
	}

	/*
	 * Like cpufreq_cooling, keep the request but not the reference:
	 * holding the policy would block its removal.
	 */
	ret = freq_qos_add_request(&policy->constraints, &dtc->cpu_req,
				   FREQ_QOS_MAX, FREQ_QOS_MAX_DEFAULT_VALUE);
	cpufreq_cpu_put(policy);
	if (ret < 0) {
		dtc->cpu_nfreqs = 0;
		return dev_err_probe(dev, ret, "CPU frequency request\n");
	}
	dtc->cpu_limit = 100 * DTC_ONE;

	return devm_add_action_or_reset(dev, dtc_cpu_remove, dtc);
}

static int apple_dtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct apple_dtc *dtc;
	u32 target = DTC_DEFAULT_TARGET, release = DTC_DEFAULT_RELEASE;
	u32 interval = DTC_DEFAULT_INTERVAL;
	int ret;

	dtc = devm_kzalloc(dev, sizeof(*dtc), GFP_KERNEL);
	if (!dtc)
		return -ENOMEM;
	dtc->dev = dev;

	dtc->kp = DTC_DEFAULT_KP;
	dtc->kits = DTC_DEFAULT_KITS;
	of_property_read_u32(np, "apple,target-millicelsius", &target);
	of_property_read_u32(np, "apple,release-millicelsius", &release);
	of_property_read_u32(np, "apple,loop-interval-ms", &interval);
	of_property_read_u32(np, "apple,loop-kp", &dtc->kp);
	of_property_read_u32(np, "apple,loop-kits", &dtc->kits);
	if (!interval || target > 200000 || release > target)
		return dev_err_probe(dev, -EINVAL, "invalid loop parameters\n");
	dtc->failsafe = true;
	dtc->alarm_mc = target;
	dtc->release_mc = release;
	dtc->ext_die_target_mc = target;
	dtc->ext_cpu_pct = DTC_PCT_NONE;
	dtc->ext_gpu_pct = DTC_PCT_NONE;
	dtc->failsafe_target_mc = DTC_DEFAULT_TARGET;
	of_property_read_u32(np, "apple,failsafe-target-millicelsius",
			     &dtc->failsafe_target_mc);
	if (dtc->failsafe_target_mc < release || dtc->failsafe_target_mc > 200000)
		return dev_err_probe(dev, -EINVAL, "invalid failsafe target\n");
	dtc->interval_ms = interval;

	ret = devm_mutex_init(dev, &dtc->lock);
	if (ret)
		return ret;

	ret = dtc_get_sensors(dtc);
	if (ret)
		return ret;
	ret = dtc_get_cpu(dtc);
	if (ret)
		return ret;

	/* A thermal loop: high priority, stopped across system suspend */
	dtc->wq = alloc_workqueue("apple-dietempctl",
				  WQ_UNBOUND | WQ_HIGHPRI | WQ_FREEZABLE, 1);
	if (!dtc->wq)
		return -ENOMEM;
	INIT_DELAYED_WORK(&dtc->work, dtc_work);
	INIT_DELAYED_WORK(&dtc->watchdog, dtc_watchdog);
	ret = devm_add_action_or_reset(dev, dtc_stop, dtc);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, dtc);
	queue_delayed_work(dtc->wq, &dtc->work, 0);
	dev_info(dev, "%u sensors, target %u mC, release %u mC, kp 0x%x, kits 0x%x, %u ms\n",
		 dtc->nsensors, target, release, dtc->kp, dtc->kits, interval);

	return 0;
}

static const struct of_device_id apple_dtc_of_match[] = {
	{ .compatible = "apple,s5l8950-dietempctl" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_dtc_of_match);

static struct platform_driver apple_dtc_driver = {
	.probe = apple_dtc_probe,
	.driver = {
		.name = "apple-dietempctl",
		.of_match_table = apple_dtc_of_match,
		.dev_groups = apple_dtc_groups,
	},
};
module_platform_driver(apple_dtc_driver);

MODULE_DESCRIPTION("Apple A6 die temperature controller");
MODULE_AUTHOR("Berkay Kösebay <brkosebay@users.noreply.github.com>");
MODULE_LICENSE("GPL");
