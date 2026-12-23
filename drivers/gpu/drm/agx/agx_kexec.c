// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Leave the GPU to the next kernel as iBoot and m1n1 leave it to the first one:
 * core off, coprocessor stopped, its memory as loaded and ps_gfx off. The next
 * kernel then starts it as on a cold boot.
 *
 * A kexec cannot be called off once drivers shut down, so the restart tool asks
 * first, through the kexec_handover attribute, and jumps only on success. It
 * passes on agx.clean=, the checksums of the clean memory. The next kernel
 * starts the GPU only if the memory matches them.
 *
 * All of this was needed on an iPhone XR with the 20G81 firmware. With the core
 * left on, the next first job hangs. With the firmware's memory left as used,
 * it does not take the init block.
 *
 * Never read the RGX registers here: that has reset an iPhone XR.
 */

#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kexec.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/sysfs.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#include <drm/drm_drv.h>

#include "agx.h"

#define ASC_CONTROL		0x44
#define ASC_CONTROL_RUN		BIT(4)

#define PS_RESET		BIT(31)
#define PS_AUTO_ENABLE		BIT(28)
#define PS_DEV_DISABLE		BIT(10)
#define PS_FLAGS		GENMASK(9, 8)
#define PS_ACTUAL		GENMASK(7, 4)
#define PS_TARGET		GENMASK(3, 0)

/*
 * The firmware keeps its own copy of the RegionC settings. Device control 0x1a
 * (FUN_0000b63c) has it take a new one at the power timer's next tick
 * (FUN_00030fd0), after which it may go idle (FUN_0002f214). The idle
 * power-off stays unset until then: a desktop is slow with it on.
 */
#define CTRL_SETTINGS		0x1a
#define C_IDLE_OFF		0x34	/* 1: turn the core off when idle */
#define C_FENDER_DELAY		0xb390	/* ms from core off to Fender off */
#define B_HWDATA_A		0x188
#define HA_POWER		0x10	/* 4 when off */
#define HA_PSTATE		0x38	/* 0 when off */

#define MAX_SEGS		8
#define MAX_SEG_SIZE		SZ_4M

/* As agx_drv.c's agx_segment_range. */
struct agx_kexec_segment {
	__le64 phys;
	__le64 iova;
	__le64 remap;
	__le32 size;
	__le32 flags;
} __packed;

static bool agx_kexec;
module_param_named(kexec, agx_kexec, bool, 0400);
MODULE_PARM_DESC(kexec, "Experimental: leave the 20G81 GPU ready for the next kernel on a kexec");

static uint agx_clean[MAX_SEGS];
static int agx_nr_clean;
module_param_array_named(clean, agx_clean, uint, &agx_nr_clean, 0400);
MODULE_PARM_DESC(clean, "Firmware memory checksums from the previous kernel's kexec_handover");

/* There is one GPU. The copies live as long as the module, which is pinned. */
static struct {
	void __iomem *asc;
	int nsegs;
	struct { u64 phys; u32 size, crc; void *copy; } seg[MAX_SEGS];
} clean;

static enum { HANDOVER_OFF, HANDOVER_READY, HANDOVER_DONE, HANDOVER_FAILED } state;
static struct agx_device *gpu;		/* set once it is in use */
static DEFINE_MUTEX(handover_lock);	/* state, and the handover itself */

static bool seg_reserved(struct device *dev, u64 phys, u64 size)
{
	struct device_node *np;
	struct resource res;
	bool ok = false;
	int i;

	for (i = 0; !ok && (np = of_parse_phandle(dev->of_node, "memory-region", i)); i++) {
		ok = of_property_read_bool(np, "no-map") &&
		     !of_address_to_resource(np, 0, &res) &&
		     res.start == phys && resource_size(&res) >= size;
		of_node_put(np);
	}
	return ok;
}

static void drop_copies(void)
{
	while (clean.nsegs)
		vfree(clean.seg[--clean.nsegs].copy);
}

/*
 * Before the firmware's first start. On a cold boot, anything unexpected only
 * means that there will be no handover: the GPU itself is used as ever. After a
 * kexec it is an error, and the GPU must not be started: its firmware may have
 * run, and then keeps addresses in memory that is now this kernel's.
 */
int agx_kexec_prepare(struct agx_device *agx, void __iomem *asc)
{
	const struct agx_kexec_segment *s = (const void *)agx->segs;
	const char *why = "firmware ranges";
	bool warm;
	int i;

	if (!agx_kexec || agx_g11g(agx) || agx->ipad_memory)
		return 0;
	/*
	 * Only kexec_file_load() leaves the property. With kexec_load(), pass
	 * agx.clean=: without either, this looks like a cold boot.
	 */
	warm = agx_nr_clean ||
	       of_property_present(of_chosen, "linux,booted-from-kexec");
	/*
	 * Once run, its memory is no longer clean: a module loaded before this
	 * one, or an earlier kernel that did not get through a handover.
	 */
	if (clean.nsegs || readl(asc + ASC_CONTROL) & ASC_CONTROL_RUN) {
		why = "firmware has already run";
		goto refuse;
	}
	if (!s || agx->nsegs < 2 || agx->nsegs > MAX_SEGS)
		goto refuse;
	if (warm && agx_nr_clean != agx->nsegs) {
		why = "no checksums from the previous kernel";
		goto refuse;
	}
	for (i = 0; i < agx->nsegs; i++) {
		u64 phys = le64_to_cpu(s[i].phys);
		u32 size = le32_to_cpu(s[i].size);
		void *map, *copy;

		if (!size || size > MAX_SEG_SIZE || !IS_ALIGNED(phys, SZ_16K) ||
		    !IS_ALIGNED(size, 4) || !seg_reserved(agx->dev, phys, size))
			goto refuse;
		/* Uncached, to see and later write what the coprocessor sees. */
		map = memremap(phys, size, MEMREMAP_WC);
		copy = vmalloc(size);
		if (!map || !copy) {
			if (map)
				memunmap(map);
			vfree(copy);
			why = "no memory";
			goto refuse;
		}
		memcpy(copy, map, size);
		memunmap(map);
		clean.seg[i].phys = phys;
		clean.seg[i].size = size;
		clean.seg[i].crc = crc32_le(~0, copy, size);
		clean.seg[i].copy = copy;
		clean.nsegs = i + 1;
		if (warm && clean.seg[i].crc != agx_clean[i]) {
			why = "firmware memory is not clean";
			goto refuse;
		}
	}
	clean.asc = asc;
	/* A reloaded module would copy used memory. */
	__module_get(THIS_MODULE);
	return 0;

refuse:
	/* Also after an earlier probe: its register mapping is gone. */
	clean.asc = NULL;
	drop_copies();
	if (warm) {
		dev_err(agx->dev, "GPU not started after a kexec: %s\n", why);
		return -EUCLEAN;
	}
	dev_warn(agx->dev, "no kexec handover: %s\n", why);
	return 0;
}

/* Is there a clean copy to hand over with? */
bool agx_kexec_armed(void)
{
	return clean.asc;
}

/* The GPU works and is open for use. */
void agx_kexec_ready(struct agx_device *agx)
{
	mutex_lock(&handover_lock);
	if (clean.asc) {
		gpu = agx;
		state = HANDOVER_READY;
	}
	mutex_unlock(&handover_lock);
}

static u32 shared(struct agx_device *agx, u32 off)
{
	return READ_ONCE(*(u32 *)(agx->buf + off));
}

static int core_off(struct agx_device *agx)
{
	u64 ha = get_unaligned_le64(agx->buf + agx->B + B_HWDATA_A) - AGX_CHUNK_VA;
	int i, ret;

	if (ha > AGX_CHUNK_SIZE - SZ_16K)
		return -EINVAL;
	WRITE_ONCE(*(u32 *)(agx->buf + agx->C + C_FENDER_DELAY), 2);
	WRITE_ONCE(*(u32 *)(agx->buf + agx->C + C_IDLE_OFF), 1);
	ret = agx_fw_control(agx, CTRL_SETTINGS);
	if (ret)
		return ret;
	for (i = 0; i < 100; i++) {
		if (shared(agx, ha + HA_POWER) == 4 && !shared(agx, ha + HA_PSTATE)) {
			/* It says so just before it asks the hardware. */
			msleep(100);
			return 0;
		}
		msleep(20);
	}
	return -ETIMEDOUT;
}

static int stop_firmware(struct agx_device *agx)
{
	u32 control;
	int ret;

	WRITE_ONCE(agx->ready, false);
	ret = apple_rtkit_shutdown(agx->rtk);
	if (ret)
		return ret;
	control = readl(clean.asc + ASC_CONTROL);
	writel(control & ~ASC_CONTROL_RUN, clean.asc + ASC_CONTROL);
	if (readl(clean.asc + ASC_CONTROL) & ASC_CONTROL_RUN)
		return -EBUSY;
	/* The mailbox shares ps_gfx: no late handler may touch it once off. */
	return apple_rtkit_mbox_stop(agx->rtk);
}

/*
 * As apple_pmgr_ps_set(). ps_gfx is always-on, so genpd leaves it alone, and
 * only the GPU and its mailbox, both stopped, are in it.
 */
static int power_off(struct device *dev)
{
	struct device_node *ps, *parent;
	struct regmap *map;
	u32 reg, val;
	int i, ret;

	ps = of_parse_phandle(dev->of_node, "power-domains", 0);
	if (!ps)
		return -ENODEV;
	ret = of_property_read_u32(ps, "reg", &reg);
	parent = of_get_parent(ps);
	of_node_put(ps);
	map = ret ? ERR_PTR(ret) : syscon_node_to_regmap(parent);
	of_node_put(parent);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = regmap_read(map, reg, &val);
	if (ret)
		return ret;
	if (val & (PS_RESET | PS_DEV_DISABLE))
		return -EIO;
	ret = regmap_write(map, reg, val & ~(PS_AUTO_ENABLE | PS_FLAGS | PS_TARGET));
	for (i = 0; !ret && i < 100; i++) {
		usleep_range(10, 20);
		ret = regmap_read(map, reg, &val);
		if (!ret && !(val & PS_ACTUAL))
			return 0;
	}
	return ret ? ret : -ETIMEDOUT;
}

/* With the power off, so that nothing in the GPU can write over it. */
static int restore_memory(void)
{
	int i, ret = 0;

	for (i = 0; !ret && i < clean.nsegs; i++) {
		void *map = memremap(clean.seg[i].phys, clean.seg[i].size, MEMREMAP_WC);

		if (!map)
			return -ENOMEM;
		/* The code never changes. */
		if (memcmp(map, clean.seg[i].copy, clean.seg[i].size)) {
			memcpy(map, clean.seg[i].copy, clean.seg[i].size);
			mb(); /* reach DRAM before reading back and before the jump */
			if (memcmp(map, clean.seg[i].copy, clean.seg[i].size))
				ret = -EIO;
		}
		memunmap(map);
	}
	return ret;
}

static int handover(struct agx_device *agx)
{
	const char *step = "jobs";
	int i, ret = -EBUSY;

	lockdep_assert_held(&handover_lock);
	/*
	 * No new ioctls, no queued jobs, and those in the firmware end. Only the
	 * scheduler's callbacks ring the firmware, and they do nothing once the
	 * device is unplugged. Whatever an open file still does stays in this
	 * kernel's memory.
	 */
	drm_dev_unplug(&agx->drm);
	drm_sched_wqueue_stop(&agx->sched);
	cancel_delayed_work_sync(&agx->sched.work_tdr);
	for (i = 0; i < 100 && !agx->wedged && !agx_fw_idle(agx); i++)
		msleep(20);
	if (agx->wedged || !agx_fw_idle(agx))
		goto out;
	step = "core off";
	ret = core_off(agx);
	if (ret)
		goto out;
	step = "firmware stop";
	ret = stop_firmware(agx);
	if (ret)
		goto out;
	step = "power off";
	ret = power_off(agx->dev);
	if (ret)
		goto out;
	step = "memory restore";
	ret = restore_memory();
out:
	state = ret ? HANDOVER_FAILED : HANDOVER_DONE;
	if (ret)
		dev_err(agx->dev, "GPU not ready for the next kernel: %s: %d\n", step, ret);
	else
		dev_info(agx->dev, "GPU ready for the next kernel\n");
	return ret;
}

/*
 * "off", or "ready", "done" or "failed" and what to pass on as agx.clean=.
 * Writing 1 gives up the GPU until the next kernel. While a program has it
 * open, that is refused with -EBUSY and nothing is changed. After any other
 * error, only a cold boot brings the GPU back.
 */
static ssize_t kexec_handover_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	static const char * const names[] = { "off", "ready", "done", "failed" };
	int i, len;

	mutex_lock(&handover_lock);
	len = sysfs_emit(buf, "%s", names[state]);
	for (i = 0; state != HANDOVER_OFF && i < clean.nsegs; i++)
		len += sysfs_emit_at(buf, len, "%c0x%08x", i ? ',' : ' ', clean.seg[i].crc);
	len += sysfs_emit_at(buf, len, "\n");
	mutex_unlock(&handover_lock);
	return len;
}

static ssize_t kexec_handover_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	mutex_lock(&handover_lock);
	if (state == HANDOVER_DONE)
		ret = 0;
	else if (state == HANDOVER_FAILED)
		ret = -EIO;
	else if (state != HANDOVER_READY)
		ret = -EOPNOTSUPP;
	else if (atomic_read(&gpu->drm.open_count))
		ret = -EBUSY;
	else
		/* Not its own error, as -EBUSY means that nothing was changed. */
		ret = handover(gpu) ? -EIO : 0;
	mutex_unlock(&handover_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_ADMIN_RW(kexec_handover);

static struct attribute *agx_kexec_attrs[] = {
	&dev_attr_kexec_handover.attr,
	NULL
};

static const struct attribute_group agx_kexec_group = {
	.attrs = agx_kexec_attrs,
};

const struct attribute_group *agx_kexec_groups[] = {
	&agx_kexec_group,
	NULL
};

/*
 * From the driver's shutdown, for a kexec that did not ask first. It cannot be
 * called off here. If this fails, the checksums keep the next kernel from
 * starting the GPU.
 */
void agx_kexec_shutdown(void)
{
	if (!kexec_reboot_in_progress())
		return;
	mutex_lock(&handover_lock);
	if (state == HANDOVER_READY)
		handover(gpu);
	mutex_unlock(&handover_lock);
}
