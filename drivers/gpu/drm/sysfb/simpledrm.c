// SPDX-License-Identifier: GPL-2.0-only

#include <linux/aperture.h>
#include <linux/clk.h>
#include <linux/iopoll.h>
#include <linux/iosys-map.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/of_address.h>
#include <linux/of_clk.h>
#include <linux/of_reserved_mem.h>
#include <linux/overflow.h>
#include <linux/platform_data/simplefb.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>

#include <video/display_timing.h>
#include <video/of_display_timing.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_rect.h>
#include <drm/drm_vblank.h>
#include <drm/drm_vblank_helper.h>

#include "drm_sysfb_helper.h"

#define DRIVER_NAME	"simpledrm"
#define DRIVER_DESC	"DRM driver for simple-framebuffer platform devices"
#define DRIVER_MAJOR	1
#define DRIVER_MINOR	0

/*
 * Helpers for simplefb
 */

static const struct drm_format_info *
simplefb_get_validated_format(struct drm_device *dev, const char *format_name)
{
	static const struct simplefb_format formats[] = SIMPLEFB_FORMATS;
	const struct simplefb_format *fmt = formats;
	const struct simplefb_format *end = fmt + ARRAY_SIZE(formats);
	const struct drm_format_info *info;

	if (!format_name) {
		drm_err(dev, "simplefb: missing framebuffer format\n");
		return ERR_PTR(-EINVAL);
	}

	while (fmt < end) {
		if (!strcmp(format_name, fmt->name)) {
			info = drm_format_info(fmt->fourcc);
			if (!info)
				return ERR_PTR(-EINVAL);
			return info;
		}
		++fmt;
	}

	drm_err(dev, "simplefb: unknown framebuffer format %s\n",
		format_name);

	return ERR_PTR(-EINVAL);
}

static int
simplefb_get_width_pd(struct drm_device *dev,
		      const struct simplefb_platform_data *pd)
{
	return drm_sysfb_get_validated_int0(dev, "width", pd->width, U16_MAX);
}

static int
simplefb_get_height_pd(struct drm_device *dev,
		       const struct simplefb_platform_data *pd)
{
	return drm_sysfb_get_validated_int0(dev, "height", pd->height, U16_MAX);
}

static int
simplefb_get_stride_pd(struct drm_device *dev,
		       const struct simplefb_platform_data *pd)
{
	return drm_sysfb_get_validated_int(dev, "stride", pd->stride, INT_MAX);
}

static const struct drm_format_info *
simplefb_get_format_pd(struct drm_device *dev,
		       const struct simplefb_platform_data *pd)
{
	return simplefb_get_validated_format(dev, pd->format);
}

static int
simplefb_read_u32_of(struct drm_device *dev, struct device_node *of_node,
		     const char *name, u32 *value)
{
	int ret = of_property_read_u32(of_node, name, value);

	if (ret)
		drm_err(dev, "simplefb: cannot parse framebuffer %s: error %d\n",
			name, ret);
	return ret;
}

static int
simplefb_read_string_of(struct drm_device *dev, struct device_node *of_node,
			const char *name, const char **value)
{
	int ret = of_property_read_string(of_node, name, value);

	if (ret)
		drm_err(dev, "simplefb: cannot parse framebuffer %s: error %d\n",
			name, ret);
	return ret;
}

static int
simplefb_get_width_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 width;
	int ret = simplefb_read_u32_of(dev, of_node, "width", &width);

	if (ret)
		return ret;
	return drm_sysfb_get_validated_int0(dev, "width", width, U16_MAX);
}

static int
simplefb_get_height_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 height;
	int ret = simplefb_read_u32_of(dev, of_node, "height", &height);

	if (ret)
		return ret;
	return drm_sysfb_get_validated_int0(dev, "height", height, U16_MAX);
}

static int
simplefb_get_stride_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 stride;
	int ret = simplefb_read_u32_of(dev, of_node, "stride", &stride);

	if (ret)
		return ret;
	return drm_sysfb_get_validated_int(dev, "stride", stride, INT_MAX);
}

static const struct drm_format_info *
simplefb_get_format_of(struct drm_device *dev, struct device_node *of_node)
{
	const char *format;
	int ret = simplefb_read_string_of(dev, of_node, "format", &format);

	if (ret)
		return ERR_PTR(ret);
	return simplefb_get_validated_format(dev, format);
}

static struct resource *
simplefb_get_memory_of(struct drm_device *dev, struct device_node *of_node)
{
	struct resource r, *res;
	int err;

	err = of_reserved_mem_region_to_resource(of_node, 0, &r);
	if (err)
		return NULL;

	res = devm_kmemdup(dev->dev, &r, sizeof(r), GFP_KERNEL);
	if (!res)
		return ERR_PTR(-ENOMEM);

	if (of_property_present(of_node, "reg"))
		drm_warn(dev, "preferring \"memory-region\" over \"reg\" property\n");

	return res;
}

static int __simplefb_get_panel_size_mm_of(struct drm_device *dev,
					   struct device_node *of_panel_node,
					   const char *name)
{
	int ret;
	u32 value;

	ret = of_property_read_u32(of_panel_node, name, &value);
	if (ret) {
		drm_dbg(dev, "simplefb: cannot parse panel %s: error %d\n",
			name, ret);
		return ret;
	} else if (value > U16_MAX) {
		drm_dbg(dev, "simplefb: panel %s of %u exceeds maximum value\n",
			name, value);
		return -EINVAL;
	}

	return value;
}

static int simplefb_get_panel_width_mm_of(struct drm_device *dev,
					  struct device_node *of_panel_node)
{
	return __simplefb_get_panel_size_mm_of(dev, of_panel_node, "width-mm");
}

static int simplefb_get_panel_height_mm_of(struct drm_device *dev,
					   struct device_node *of_panel_node)
{
	return __simplefb_get_panel_size_mm_of(dev, of_panel_node, "height-mm");
}

/*
 * Simple Framebuffer device
 */

#define H9G_NUM_EXTRA_MODES		4

#define SIMPLEDRM_ROT_MODES		3

struct simpledrm_device {
	struct drm_sysfb_device sysfb;
	void __iomem *h9g;
	struct drm_display_mode h9g_modes[H9G_NUM_EXTRA_MODES];
	u16 h9g_boot_subframes;

	/*
	 * Scanout rotation (device tree "rotation", 0, 90 or 270): the mode is
	 * the upright size, and each damaged rectangle is turned as it is copied
	 * to the scanout, so that compositors render unrotated.  scan_width and
	 * scan_height are the scanout's own size.  rot_modes are the other modes
	 * offered then: the scanout's own shape, and both at half size, each
	 * pixel copied as a 2 x 2 block.  row holds one scanout row, tile one
	 * turned tile for the NEON copy.
	 */
	unsigned int rotation;
	unsigned int scan_width, scan_height;
	struct drm_display_mode rot_modes[SIMPLEDRM_ROT_MODES];
	unsigned int rot_mode_count;
	u32 *row;
	u32 *tile;

	/* clocks */
#if defined CONFIG_OF && defined CONFIG_COMMON_CLK
	unsigned int clk_count;
	struct clk **clks;
#endif
	/* regulators */
#if defined CONFIG_OF && defined CONFIG_REGULATOR
	unsigned int regulator_count;
	struct regulator **regulators;
	bool regulators_off_in_sleep;
#endif
	/* power-domains */
#if defined CONFIG_OF && defined CONFIG_PM_GENERIC_DOMAINS
	int pwr_dom_count;
	struct device **pwr_dom_devs;
	struct device_link **pwr_dom_links;
#endif

	/* modesetting */
	u32 formats[DRM_SYSFB_PLANE_NFORMATS(1)];
	struct drm_plane primary_plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
};

/*
 * Hardware
 */

#if defined CONFIG_OF && defined CONFIG_COMMON_CLK
/*
 * Clock handling code.
 *
 * Here we handle the clocks property of our "simple-framebuffer" dt node.
 * This is necessary so that we can make sure that any clocks needed by
 * the display engine that the bootloader set up for us (and for which it
 * provided a simplefb dt node), stay up, for the life of the simplefb
 * driver.
 *
 * When the driver unloads, we cleanly disable, and then release the clocks.
 *
 * We only complain about errors here, no action is taken as the most likely
 * error can only happen due to a mismatch between the bootloader which set
 * up simplefb, and the clock definitions in the device tree. Chances are
 * that there are no adverse effects, and if there are, a clean teardown of
 * the fb probe will not help us much either. So just complain and carry on,
 * and hope that the user actually gets a working fb at the end of things.
 */

static void simpledrm_device_release_clocks(void *res)
{
	struct simpledrm_device *sdev = res;
	unsigned int i;

	for (i = 0; i < sdev->clk_count; ++i) {
		if (sdev->clks[i]) {
			clk_disable_unprepare(sdev->clks[i]);
			clk_put(sdev->clks[i]);
		}
	}
}

static int simpledrm_device_init_clocks(struct simpledrm_device *sdev)
{
	struct drm_device *dev = &sdev->sysfb.dev;
	struct platform_device *pdev = to_platform_device(dev->dev);
	struct device_node *of_node = pdev->dev.of_node;
	struct clk *clock;
	unsigned int i;
	int ret;

	if (dev_get_platdata(&pdev->dev) || !of_node)
		return 0;

	sdev->clk_count = of_clk_get_parent_count(of_node);
	if (!sdev->clk_count)
		return 0;

	sdev->clks = drmm_kzalloc(dev, sdev->clk_count * sizeof(sdev->clks[0]),
				  GFP_KERNEL);
	if (!sdev->clks)
		return -ENOMEM;

	for (i = 0; i < sdev->clk_count; ++i) {
		clock = of_clk_get(of_node, i);
		if (IS_ERR(clock)) {
			ret = PTR_ERR(clock);
			if (ret == -EPROBE_DEFER)
				goto err;
			drm_err(dev, "clock %u not found: %d\n", i, ret);
			continue;
		}
		ret = clk_prepare_enable(clock);
		if (ret) {
			drm_err(dev, "failed to enable clock %u: %d\n",
				i, ret);
			clk_put(clock);
			continue;
		}
		sdev->clks[i] = clock;
	}

	return devm_add_action_or_reset(&pdev->dev,
					simpledrm_device_release_clocks,
					sdev);

err:
	while (i) {
		--i;
		if (sdev->clks[i]) {
			clk_disable_unprepare(sdev->clks[i]);
			clk_put(sdev->clks[i]);
		}
	}
	return ret;
}
#else
static int simpledrm_device_init_clocks(struct simpledrm_device *sdev)
{
	return 0;
}
#endif

#if defined CONFIG_OF && defined CONFIG_REGULATOR

#define SUPPLY_SUFFIX "-supply"

/*
 * Regulator handling code.
 *
 * Here we handle the num-supplies and vin*-supply properties of our
 * "simple-framebuffer" dt node. This is necessary so that we can make sure
 * that any regulators needed by the display hardware that the bootloader
 * set up for us (and for which it provided a simplefb dt node), stay up,
 * for the life of the simplefb driver.
 *
 * When the driver unloads, we cleanly disable, and then release the
 * regulators.
 *
 * We only complain about errors here, no action is taken as the most likely
 * error can only happen due to a mismatch between the bootloader which set
 * up simplefb, and the regulator definitions in the device tree. Chances are
 * that there are no adverse effects, and if there are, a clean teardown of
 * the fb probe will not help us much either. So just complain and carry on,
 * and hope that the user actually gets a working fb at the end of things.
 */

static void simpledrm_device_release_regulators(void *res)
{
	struct simpledrm_device *sdev = res;
	unsigned int i;

	for (i = 0; i < sdev->regulator_count; ++i) {
		if (sdev->regulators[i]) {
			regulator_disable(sdev->regulators[i]);
			regulator_put(sdev->regulators[i]);
		}
	}
}

static int simpledrm_device_init_regulators(struct simpledrm_device *sdev)
{
	struct drm_device *dev = &sdev->sysfb.dev;
	struct platform_device *pdev = to_platform_device(dev->dev);
	struct device_node *of_node = pdev->dev.of_node;
	struct property *prop;
	struct regulator *regulator;
	const char *p;
	unsigned int count = 0, i = 0;
	int ret;

	if (dev_get_platdata(&pdev->dev) || !of_node)
		return 0;

	/* Count the number of regulator supplies */
	for_each_property_of_node(of_node, prop) {
		p = strstr(prop->name, SUPPLY_SUFFIX);
		if (p && p != prop->name)
			++count;
	}

	if (!count)
		return 0;

	sdev->regulators = drmm_kzalloc(dev,
					count * sizeof(sdev->regulators[0]),
					GFP_KERNEL);
	if (!sdev->regulators)
		return -ENOMEM;

	for_each_property_of_node(of_node, prop) {
		char name[32]; /* 32 is max size of property name */
		size_t len;

		p = strstr(prop->name, SUPPLY_SUFFIX);
		if (!p || p == prop->name)
			continue;
		len = strlen(prop->name) - strlen(SUPPLY_SUFFIX) + 1;
		strscpy(name, prop->name, min(sizeof(name), len));

		regulator = regulator_get_optional(&pdev->dev, name);
		if (IS_ERR(regulator)) {
			ret = PTR_ERR(regulator);
			if (ret == -EPROBE_DEFER)
				goto err;
			drm_err(dev, "regulator %s not found: %d\n",
				name, ret);
			continue;
		}

		ret = regulator_enable(regulator);
		if (ret) {
			drm_err(dev, "failed to enable regulator %u: %d\n",
				i, ret);
			regulator_put(regulator);
			continue;
		}

		sdev->regulators[i++] = regulator;
	}
	sdev->regulator_count = i;
	sdev->regulators_off_in_sleep = of_device_is_compatible(of_node, "apple,simple-framebuffer");

	return devm_add_action_or_reset(&pdev->dev,
					simpledrm_device_release_regulators,
					sdev);

err:
	while (i) {
		--i;
		if (sdev->regulators[i]) {
			regulator_disable(sdev->regulators[i]);
			regulator_put(sdev->regulators[i]);
		}
	}
	return ret;
}

/*
 * On Apple devices the panel supply (the ADT's lcd_ldo) goes off in system
 * sleep, as it does on iOS. The display pipe keeps scanning out the
 * framebuffer, so the panel picks the stream up again once its supply is
 * back. Other platforms keep their supplies on over sleep, as before.
 */
static void simpledrm_device_suspend_regulators(struct simpledrm_device *sdev)
{
	unsigned int i;

	if (!sdev->regulators_off_in_sleep)
		return;

	for (i = sdev->regulator_count; i--; )
		regulator_disable(sdev->regulators[i]);
}

static void simpledrm_device_resume_regulators(struct simpledrm_device *sdev)
{
	struct drm_device *dev = &sdev->sysfb.dev;
	unsigned int i;
	int ret;

	if (!sdev->regulators_off_in_sleep)
		return;

	for (i = 0; i < sdev->regulator_count; ++i) {
		ret = regulator_enable(sdev->regulators[i]);
		if (ret)
			drm_err(dev, "failed to enable regulator %u: %d\n", i, ret);
	}
}
#else
static int simpledrm_device_init_regulators(struct simpledrm_device *sdev)
{
	return 0;
}

static void simpledrm_device_suspend_regulators(struct simpledrm_device *sdev)
{
}

static void simpledrm_device_resume_regulators(struct simpledrm_device *sdev)
{
}
#endif

#if defined CONFIG_OF && defined CONFIG_PM_GENERIC_DOMAINS
/*
 * Generic power domain handling code.
 *
 * Here we handle the power-domains properties of our "simple-framebuffer"
 * dt node. This is only necessary if there is more than one power-domain.
 * A single power-domains is handled automatically by the driver core. Multiple
 * power-domains have to be handled by drivers since the driver core can't know
 * the correct power sequencing. Power sequencing is not an issue for simpledrm
 * since the bootloader has put the power domains already in the correct state.
 * simpledrm has only to ensure they remain active for its lifetime.
 *
 * When the driver unloads, we detach from the power-domains.
 *
 * We only complain about errors here, no action is taken as the most likely
 * error can only happen due to a mismatch between the bootloader which set
 * up the "simple-framebuffer" dt node, and the PM domain providers in the
 * device tree. Chances are that there are no adverse effects, and if there are,
 * a clean teardown of the fb probe will not help us much either. So just
 * complain and carry on, and hope that the user actually gets a working fb at
 * the end of things.
 */
static void simpledrm_device_detach_genpd(void *res)
{
	int i;
	struct simpledrm_device *sdev = res;

	if (sdev->pwr_dom_count <= 1)
		return;

	for (i = sdev->pwr_dom_count - 1; i >= 0; i--) {
		if (sdev->pwr_dom_links[i])
			device_link_del(sdev->pwr_dom_links[i]);
		if (!IS_ERR_OR_NULL(sdev->pwr_dom_devs[i]))
			dev_pm_domain_detach(sdev->pwr_dom_devs[i], true);
	}
}

static int simpledrm_device_attach_genpd(struct simpledrm_device *sdev)
{
	struct device *dev = sdev->sysfb.dev.dev;
	int i;

	sdev->pwr_dom_count = of_count_phandle_with_args(dev->of_node, "power-domains",
							 "#power-domain-cells");
	/*
	 * Single power-domain devices are handled by driver core nothing to do
	 * here. The same for device nodes without "power-domains" property.
	 */
	if (sdev->pwr_dom_count <= 1)
		return 0;

	sdev->pwr_dom_devs = devm_kzalloc_objs(dev, *sdev->pwr_dom_devs,
					       sdev->pwr_dom_count);
	if (!sdev->pwr_dom_devs)
		return -ENOMEM;

	sdev->pwr_dom_links = devm_kzalloc_objs(dev, *sdev->pwr_dom_links,
						sdev->pwr_dom_count);
	if (!sdev->pwr_dom_links)
		return -ENOMEM;

	for (i = 0; i < sdev->pwr_dom_count; i++) {
		sdev->pwr_dom_devs[i] = dev_pm_domain_attach_by_id(dev, i);
		if (IS_ERR(sdev->pwr_dom_devs[i])) {
			int ret = PTR_ERR(sdev->pwr_dom_devs[i]);
			if (ret == -EPROBE_DEFER) {
				simpledrm_device_detach_genpd(sdev);
				return ret;
			}
			drm_warn(&sdev->sysfb.dev,
				 "pm_domain_attach_by_id(%u) failed: %d\n", i, ret);
			continue;
		}

		sdev->pwr_dom_links[i] = device_link_add(dev,
							 sdev->pwr_dom_devs[i],
							 DL_FLAG_STATELESS |
							 DL_FLAG_PM_RUNTIME |
							 DL_FLAG_RPM_ACTIVE);
		if (!sdev->pwr_dom_links[i])
			drm_warn(&sdev->sysfb.dev, "failed to link power-domain %d\n", i);
	}

	return devm_add_action_or_reset(dev, simpledrm_device_detach_genpd, sdev);
}
#else
static int simpledrm_device_attach_genpd(struct simpledrm_device *sdev)
{
	return 0;
}
#endif

/*
 * Modesetting
 */

#define H9G_M3_CONTROL			0x8008
#define H9G_MODE			0x15808
#define H9G_IRQ_ENABLE			0x15824
#define H9G_OUTPUT_ENABLE		0x18060
#define H9G_EXTRA_SUBFRAMES		0x18050
#define H9G_SUBFRAME_LINES		0x18708
#define H9G_ACTIVE_SUBFRAMES		0x1870c
#define H9G_EXTRA_SUBFRAMES_WRITE	0x98050
#define H9G_ACTIVE_SUBFRAME_COUNT	2
#define H9G_BOOT_SUBFRAMES		2

struct simpledrm_h9g_timing {
	u32 clock;
	u32 flags;
	u16 hsync_start;
	u16 hsync_end;
	u16 htotal;
	u16 vsync_start;
	u16 vsync_end;
	u16 subframe_lines;
};

/*
 * Extra blank subframes inserted after the 2 active scanout subframes on a
 * fixed 240 Hz subframe clock: 0 -> 120 Hz, 2 (boot) -> 60 Hz, 3 -> 48 Hz,
 * 6 -> 30 Hz, 8 -> 24 Hz.
 */
static const u16 simpledrm_h9g_extra_subframes[H9G_NUM_EXTRA_MODES] = {
	0, 3, 6, 8,
};

static bool simpledrm_h9g_write(struct simpledrm_device *sdev, u16 subframes)
{
	u32 value;

	writel(subframes, sdev->h9g + H9G_EXTRA_SUBFRAMES_WRITE);
	return !readl_poll_timeout(sdev->h9g + H9G_EXTRA_SUBFRAMES, value,
				   (u16)value == subframes, 10, 1000);
}

static void simpledrm_h9g_restore(void *data)
{
	struct simpledrm_device *sdev = data;

	if (!simpledrm_h9g_write(sdev, sdev->h9g_boot_subframes))
		drm_err(&sdev->sysfb.dev, "failed to restore H9G boot cadence\n");
}

static bool simpledrm_h9g_parse_timing(struct device_node *display,
				       const struct drm_display_mode *fb_mode,
				       struct simpledrm_h9g_timing *timing)
{
	struct display_timing dt;
	u64 htotal, vtotal, subframe_lines, max_vtotal;
	u32 clock_khz;
	u16 max_extra = H9G_BOOT_SUBFRAMES;
	unsigned int i;

	if (of_get_display_timing(display, "panel-timing", &dt))
		return false;

	if (dt.flags & (DISPLAY_FLAGS_INTERLACED | DISPLAY_FLAGS_DOUBLESCAN |
			DISPLAY_FLAGS_DOUBLECLK))
		return false;

	if (dt.hactive.typ != fb_mode->hdisplay ||
	    dt.vactive.typ != fb_mode->vdisplay)
		return false;

	clock_khz = dt.pixelclock.typ / 1000;
	if (!clock_khz)
		return false;

	htotal = (u64)dt.hactive.typ + dt.hfront_porch.typ +
		 dt.hsync_len.typ + dt.hback_porch.typ;
	vtotal = (u64)dt.vactive.typ + dt.vfront_porch.typ +
		 dt.vsync_len.typ + dt.vback_porch.typ;
	if (htotal > U16_MAX || vtotal % H9G_ACTIVE_SUBFRAME_COUNT)
		return false;

	subframe_lines = vtotal / H9G_ACTIVE_SUBFRAME_COUNT;
	if (!subframe_lines || subframe_lines > U16_MAX)
		return false;

	for (i = 0; i < ARRAY_SIZE(simpledrm_h9g_extra_subframes); i++)
		max_extra = max(max_extra, simpledrm_h9g_extra_subframes[i]);
	max_vtotal = (u64)(H9G_ACTIVE_SUBFRAME_COUNT + max_extra) *
		     subframe_lines;
	if (max_vtotal > U16_MAX)
		return false;

	timing->clock = clock_khz;
	timing->flags = 0;
	if (dt.flags & DISPLAY_FLAGS_HSYNC_HIGH)
		timing->flags |= DRM_MODE_FLAG_PHSYNC;
	else if (dt.flags & DISPLAY_FLAGS_HSYNC_LOW)
		timing->flags |= DRM_MODE_FLAG_NHSYNC;
	if (dt.flags & DISPLAY_FLAGS_VSYNC_HIGH)
		timing->flags |= DRM_MODE_FLAG_PVSYNC;
	else if (dt.flags & DISPLAY_FLAGS_VSYNC_LOW)
		timing->flags |= DRM_MODE_FLAG_NVSYNC;
	timing->hsync_start = dt.hactive.typ + dt.hfront_porch.typ;
	timing->hsync_end = timing->hsync_start + dt.hsync_len.typ;
	timing->htotal = htotal;
	timing->vsync_start = dt.vactive.typ + dt.vfront_porch.typ;
	timing->vsync_end = timing->vsync_start + dt.vsync_len.typ;
	timing->subframe_lines = subframe_lines;
	return true;
}

static bool simpledrm_h9g_mode_subframes(const struct simpledrm_device *sdev,
					 const struct drm_display_mode *mode,
					 u16 *subframes)
{
	unsigned int i;

	if (drm_mode_equal(mode, &sdev->sysfb.fb_mode)) {
		*subframes = sdev->h9g_boot_subframes;
		return true;
	}
	for (i = 0; i < ARRAY_SIZE(sdev->h9g_modes); i++) {
		if (drm_mode_equal(mode, &sdev->h9g_modes[i])) {
			*subframes = simpledrm_h9g_extra_subframes[i];
			return true;
		}
	}
	return false;
}

static void simpledrm_h9g_init(struct simpledrm_device *sdev)
{
	struct drm_sysfb_device *sysfb = &sdev->sysfb;
	struct device *dev = sysfb->dev.dev;
	struct simpledrm_h9g_timing timing;
	struct device_node *display;
	struct resource res;
	void __iomem *regs;
	unsigned int i;
	u16 subframes;
	int ret = -ENODEV;

	/* Internal panel behind an A10X H9G pipe with panel-timing in DT */
	display = of_parse_phandle(dev->of_node, "display", 0);
	if (!display)
		return;
	if (of_device_is_compatible(display, "apple,t8011-h9g-display") &&
	    simpledrm_h9g_parse_timing(display, &sysfb->fb_mode, &timing))
		ret = of_address_to_resource(display, 0, &res);
	of_node_put(display);
	if (ret || resource_size(&res) < H9G_EXTRA_SUBFRAMES_WRITE + sizeof(u32))
		return;
	regs = devm_ioremap_resource(dev, &res);
	if (IS_ERR(regs))
		return;
	subframes = readl(regs + H9G_EXTRA_SUBFRAMES);
	/* Adopt only the boot scanout with the firmware processor stopped. */
	if (readl(regs + H9G_M3_CONTROL) != 3 || readl(regs + H9G_MODE) != 1 ||
	    readl(regs + H9G_IRQ_ENABLE) || readl(regs + H9G_OUTPUT_ENABLE) ||
	    readl(regs + H9G_SUBFRAME_LINES) != timing.subframe_lines ||
	    readl(regs + H9G_ACTIVE_SUBFRAMES) != 0x200 ||
	    subframes != H9G_BOOT_SUBFRAMES)
		return;

	sdev->h9g = regs;
	sdev->h9g_boot_subframes = subframes;
	if (devm_add_action_or_reset(dev, simpledrm_h9g_restore, sdev)) {
		sdev->h9g = NULL;
		return;
	}

	/* The boot link runs at the same pixel clock for every cadence. */
	sysfb->fb_mode.clock = timing.clock;
	sysfb->fb_mode.flags = timing.flags;
	sysfb->fb_mode.hsync_start = timing.hsync_start;
	sysfb->fb_mode.hsync_end = timing.hsync_end;
	sysfb->fb_mode.htotal = timing.htotal;
	sysfb->fb_mode.vsync_start = timing.vsync_start;
	sysfb->fb_mode.vsync_end = timing.vsync_end;
	sysfb->fb_mode.vtotal = (H9G_ACTIVE_SUBFRAME_COUNT + subframes) *
				timing.subframe_lines;
	for (i = 0; i < ARRAY_SIZE(sdev->h9g_modes); i++) {
		sdev->h9g_modes[i] = sysfb->fb_mode;
		sdev->h9g_modes[i].vtotal = (H9G_ACTIVE_SUBFRAME_COUNT +
					     simpledrm_h9g_extra_subframes[i]) *
					    timing.subframe_lines;
	}
}

/*
 * A turned scanout
 */

#define SIMPLEDRM_TILE 32

#if IS_BUILTIN(CONFIG_DRM_SIMPLEDRM) && IS_ENABLED(CONFIG_ARM) && \
	IS_ENABLED(CONFIG_KERNEL_MODE_NEON)
#include <asm/neon.h>
#include <asm/simd.h>
#include "simpledrm_neon.h"
#define SIMPLEDRM_NEON 1
#else
#define SIMPLEDRM_NEON 0
#endif

/*
 * Copy CLIP of the XRGB8888 framebuffer SRC to the scanout in its own shape,
 * unturned.  At zoom z each pixel is a z x z block, as in
 * simpledrm_blit_rotated.
 */
static void simpledrm_blit_straight(struct simpledrm_device *sdev,
				    const u8 *src, unsigned int src_pitch,
				    const struct drm_rect *clip, unsigned int z)
{
	struct drm_sysfb_device *sysfb = &sdev->sysfb;
	unsigned int w = clip->x2 - clip->x1, y, i, k;

	for (y = clip->y1; y < clip->y2; y++) {
		const u32 *px = (const u32 *)(src + y * src_pitch) + clip->x1;

		if (z == 1) {
			iosys_map_memcpy_to(&sysfb->fb_addr,
					    y * sysfb->fb_pitch + clip->x1 * 4,
					    px, w * 4);
			continue;
		}
		for (i = 0; i < w; i++)
			for (k = 0; k < z; k++)
				sdev->row[i * z + k] = px[i];
		for (k = 0; k < z; k++)
			iosys_map_memcpy_to(&sysfb->fb_addr,
					    (y * z + k) * sysfb->fb_pitch + clip->x1 * z * 4,
					    sdev->row, w * z * 4);
	}
}

/*
 * Copy CLIP of the upright XRGB8888 framebuffer SRC (pitch SRC_PITCH) to the
 * scanout, turned.  For rotation 90 the upright pixel (x, y) is at scanout
 * (scan_width - 1 - y, x), as fbcon's rotate:1 draws; for 270 at
 * (y, scan_height - 1 - x).  The copy goes in tiles of SIMPLEDRM_TILE squared
 * pixels: a tile reads short runs of SIMPLEDRM_TILE rows, which stay in the
 * cache, and writes each of its columns as one run of a scanout row, built in
 * sdev->row and copied at once, so that a write-combined scanout sees runs.
 * At zoom z the run holds each pixel z times and is written to z rows.
 */
static void simpledrm_blit_rotated(struct simpledrm_device *sdev, const u8 *src,
				   unsigned int src_pitch, const struct drm_rect *clip,
				   unsigned int z)
{
	struct drm_sysfb_device *sysfb = &sdev->sysfb;
	unsigned int tx, ty, x, i;

	for (ty = clip->y1; ty < clip->y2; ty += SIMPLEDRM_TILE) {
		unsigned int y2 = min_t(unsigned int, ty + SIMPLEDRM_TILE, clip->y2);
		unsigned int count = y2 - ty;

		for (tx = clip->x1; tx < clip->x2; tx += SIMPLEDRM_TILE) {
			unsigned int x2 = min_t(unsigned int, tx + SIMPLEDRM_TILE, clip->x2);

#if SIMPLEDRM_NEON
			/* the common case, unzoomed and turned 90, in 4x4 blocks */
			if (z == 1 && sdev->rotation == 90 && sdev->tile && !((x2 - tx) & 3) &&
			    !(count & 3) && may_use_simd()) {
				unsigned int r;

				kernel_neon_begin();
				simpledrm_neon_turn90_tile(sdev->tile, SIMPLEDRM_TILE,
							   src + ty * src_pitch + tx * 4, src_pitch,
							   x2 - tx, count);
				kernel_neon_end();
				for (r = 0; r < x2 - tx; r++) {
					size_t off = (tx + r) * sysfb->fb_pitch +
						     (sdev->scan_width - y2) * 4;

					iosys_map_memcpy_to(&sysfb->fb_addr, off,
							    sdev->tile + r * SIMPLEDRM_TILE,
							    count * 4);
				}
				continue;
			}
#endif
			for (x = tx; x < x2; x++) {
				const u8 *px = src + x * 4;
				long step = src_pitch;
				unsigned int line, start, k;

				if (sdev->rotation == 90) {
					px += (y2 - 1) * src_pitch;
					step = -step;
					line = x * z;
					start = sdev->scan_width - y2 * z;
				} else {
					px += ty * src_pitch;
					line = sdev->scan_height - (x + 1) * z;
					start = ty * z;
				}
				for (i = 0; i < count; i++, px += step)
					for (k = 0; k < z; k++)
						sdev->row[i * z + k] = *(const u32 *)px;
				for (k = 0; k < z; k++)
					iosys_map_memcpy_to(&sysfb->fb_addr,
							    (line + k) * sysfb->fb_pitch + start * 4,
							    sdev->row, count * z * 4);
			}
		}
	}
}

/*
 * Which of the offered modes a plane of this size is: upright (turned in the
 * copy) or the scanout's own shape, at full or at half size.
 */
static bool simpledrm_rot_layout(const struct simpledrm_device *sdev,
				 const struct drm_rect *dst, bool *turned,
				 unsigned int *zoom)
{
	unsigned int w = drm_rect_width(dst), h = drm_rect_height(dst), z;

	for (z = 1; z <= 2; z++) {
		if (w * z == sdev->scan_height && h * z == sdev->scan_width) {
			*turned = true;
			*zoom = z;
			return true;
		}
		if (w * z == sdev->scan_width && h * z == sdev->scan_height) {
			*turned = false;
			*zoom = z;
			return true;
		}
	}
	return false;
}

/* drm_sysfb_plane_helper_atomic_update() for a turned scanout. */
static void simpledrm_rot_plane_helper_atomic_update(struct drm_plane *plane,
						     struct drm_atomic_commit *state)
{
	struct drm_device *dev = plane->dev;
	struct drm_sysfb_device *sysfb = to_drm_sysfb_device(dev);
	struct simpledrm_device *sdev = container_of(sysfb, struct simpledrm_device, sysfb);
	struct drm_plane_state *plane_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_plane_state *old_plane_state = drm_atomic_get_old_plane_state(state, plane);
	struct drm_shadow_plane_state *shadow_plane_state = to_drm_shadow_plane_state(plane_state);
	struct drm_framebuffer *fb = plane_state->fb;
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect damage;
	unsigned int zoom;
	bool turned;
	int ret, idx;

	ret = drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE);
	if (ret)
		return;

	if (!drm_dev_enter(dev, &idx))
		goto out_drm_gem_fb_end_cpu_access;

	/* only the native format is offered when rotated */
	if (fb->format != sysfb->fb_format || shadow_plane_state->data[0].is_iomem ||
	    !simpledrm_rot_layout(sdev, &plane_state->dst, &turned, &zoom))
		goto out_drm_dev_exit;

	drm_atomic_helper_damage_iter_init(&iter, old_plane_state, plane_state);
	drm_atomic_for_each_plane_damage(&iter, &damage) {
		const u8 *src = shadow_plane_state->data[0].vaddr;
		struct drm_rect dst_clip = plane_state->dst;

		if (!drm_rect_intersect(&dst_clip, &damage))
			continue;

		if (turned)
			simpledrm_blit_rotated(sdev, src, fb->pitches[0], &damage, zoom);
		else
			simpledrm_blit_straight(sdev, src, fb->pitches[0], &damage, zoom);
	}

out_drm_dev_exit:
	drm_dev_exit(idx);
out_drm_gem_fb_end_cpu_access:
	drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
}

static void simpledrm_rot_plane_helper_atomic_disable(struct drm_plane *plane,
						      struct drm_atomic_commit *state)
{
	struct drm_device *dev = plane->dev;
	struct drm_sysfb_device *sysfb = to_drm_sysfb_device(dev);
	struct simpledrm_device *sdev = container_of(sysfb, struct simpledrm_device, sysfb);
	int idx;

	if (!drm_dev_enter(dev, &idx))
		return;

	/* Clear screen to black if disabled */
	iosys_map_memset(&sysfb->fb_addr, 0, 0, sysfb->fb_pitch * sdev->scan_height);

	drm_dev_exit(idx);
}

static enum drm_mode_status simpledrm_rot_mode_valid(struct drm_crtc *crtc,
						     const struct drm_display_mode *mode)
{
	struct drm_sysfb_device *sysfb = to_drm_sysfb_device(crtc->dev);
	struct simpledrm_device *sdev = container_of(sysfb, struct simpledrm_device, sysfb);
	enum drm_mode_status status;
	unsigned int i;

	status = drm_crtc_helper_mode_valid_fixed(crtc, mode, &sysfb->fb_mode);
	for (i = 0; status != MODE_OK && i < sdev->rot_mode_count; i++)
		status = drm_crtc_helper_mode_valid_fixed(crtc, mode, &sdev->rot_modes[i]);
	return status;
}

static int simpledrm_rot_get_modes(struct drm_connector *connector)
{
	struct drm_sysfb_device *sysfb = to_drm_sysfb_device(connector->dev);
	struct simpledrm_device *sdev = container_of(sysfb, struct simpledrm_device, sysfb);
	struct drm_display_mode *mode;
	unsigned int i;
	/* the upright mode, preferred */
	int count = drm_sysfb_connector_helper_get_modes(connector);

	for (i = 0; i < sdev->rot_mode_count; i++) {
		mode = drm_mode_duplicate(connector->dev, &sdev->rot_modes[i]);
		if (!mode)
			continue;
		mode->type = DRM_MODE_TYPE_DRIVER;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}
	return count;
}

static enum drm_mode_status simpledrm_mode_valid(struct drm_crtc *crtc,
					       const struct drm_display_mode *mode)
{
	struct drm_sysfb_device *sysfb = to_drm_sysfb_device(crtc->dev);
	struct simpledrm_device *sdev = container_of(sysfb, struct simpledrm_device, sysfb);
	u16 subframes;

	if (simpledrm_h9g_mode_subframes(sdev, mode, &subframes))
		return MODE_OK;
	return MODE_BAD;
}

static void simpledrm_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_sysfb_device *sysfb = to_drm_sysfb_device(crtc->dev);
	struct simpledrm_device *sdev = container_of(sysfb, struct simpledrm_device, sysfb);
	const struct drm_crtc_state *new_state = drm_atomic_get_new_crtc_state(state, crtc);
	u16 subframes = sdev->h9g_boot_subframes;
	int idx;

	if (!drm_dev_enter(crtc->dev, &idx))
		return;

	simpledrm_h9g_mode_subframes(sdev, &new_state->mode, &subframes);
	if (!simpledrm_h9g_write(sdev, subframes))
		drm_err(crtc->dev, "failed to set H9G extra subframes to %u\n", subframes);

	drm_dev_exit(idx);

	drm_crtc_vblank_on(crtc);
}

static int simpledrm_get_modes(struct drm_connector *connector)
{
	struct drm_sysfb_device *sysfb = to_drm_sysfb_device(connector->dev);
	struct simpledrm_device *sdev = container_of(sysfb, struct simpledrm_device, sysfb);
	struct drm_display_mode *mode;
	unsigned int i;
	int count = drm_sysfb_connector_helper_get_modes(connector);

	for (i = 0; i < ARRAY_SIZE(sdev->h9g_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &sdev->h9g_modes[i]);
		if (!mode)
			continue;
		mode->type = DRM_MODE_TYPE_DRIVER;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}
	return count;
}

static const u64 simpledrm_primary_plane_format_modifiers[] = {
	DRM_SYSFB_PLANE_FORMAT_MODIFIERS,
};

static const struct drm_plane_helper_funcs simpledrm_primary_plane_helper_funcs = {
	DRM_SYSFB_PLANE_HELPER_FUNCS,
};

/*
 * A turned scanout: the copy is this driver's, and there is no scanout
 * buffer for the panic screen, which would draw unturned.
 */
static const struct drm_plane_helper_funcs simpledrm_rot_primary_plane_helper_funcs = {
	.begin_fb_access = drm_sysfb_plane_helper_begin_fb_access,
	.end_fb_access = drm_sysfb_plane_helper_end_fb_access,
	.atomic_check = drm_sysfb_plane_helper_atomic_check,
	.atomic_update = simpledrm_rot_plane_helper_atomic_update,
	.atomic_disable = simpledrm_rot_plane_helper_atomic_disable,
};

static const struct drm_plane_funcs simpledrm_primary_plane_funcs = {
	DRM_SYSFB_PLANE_FUNCS,
	.destroy = drm_plane_cleanup,
};

static const struct drm_crtc_helper_funcs simpledrm_crtc_helper_funcs = {
	DRM_SYSFB_CRTC_HELPER_FUNCS,
	.atomic_flush = drm_crtc_vblank_atomic_flush,
	.atomic_enable = drm_crtc_vblank_atomic_enable,
	.atomic_disable = drm_crtc_vblank_atomic_disable,
};

/* Only a display with an adopted H9G boot scanout offers alternate cadences. */
static const struct drm_crtc_helper_funcs simpledrm_h9g_crtc_helper_funcs = {
	.mode_valid = simpledrm_mode_valid,
	.atomic_check = drm_sysfb_crtc_helper_atomic_check,
	.atomic_flush = drm_crtc_vblank_atomic_flush,
	.atomic_enable = simpledrm_atomic_enable,
	.atomic_disable = drm_crtc_vblank_atomic_disable,
};

static const struct drm_crtc_helper_funcs simpledrm_rot_crtc_helper_funcs = {
	.mode_valid = simpledrm_rot_mode_valid,
	.atomic_check = drm_sysfb_crtc_helper_atomic_check,
	.atomic_flush = drm_crtc_vblank_atomic_flush,
	.atomic_enable = drm_crtc_vblank_atomic_enable,
	.atomic_disable = drm_crtc_vblank_atomic_disable,
};

static const struct drm_crtc_funcs simpledrm_crtc_funcs = {
	DRM_SYSFB_CRTC_FUNCS,
	DRM_CRTC_VBLANK_TIMER_FUNCS,
	.destroy = drm_crtc_cleanup,
};

static const struct drm_encoder_funcs simpledrm_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static const struct drm_connector_helper_funcs simpledrm_connector_helper_funcs = {
	DRM_SYSFB_CONNECTOR_HELPER_FUNCS,
};

static const struct drm_connector_helper_funcs simpledrm_h9g_connector_helper_funcs = {
	.get_modes = simpledrm_get_modes,
};

static const struct drm_connector_helper_funcs simpledrm_rot_connector_helper_funcs = {
	.get_modes = simpledrm_rot_get_modes,
};

static const struct drm_connector_funcs simpledrm_connector_funcs = {
	DRM_SYSFB_CONNECTOR_FUNCS,
	.destroy = drm_connector_cleanup,
};

static const struct drm_mode_config_funcs simpledrm_mode_config_funcs = {
	DRM_SYSFB_MODE_CONFIG_FUNCS,
};

/*
 * Init / Cleanup
 */

static struct simpledrm_device *simpledrm_device_create(struct drm_driver *drv,
							struct platform_device *pdev)
{
	const struct simplefb_platform_data *pd = dev_get_platdata(&pdev->dev);
	struct device_node *of_node = pdev->dev.of_node;
	struct simpledrm_device *sdev;
	struct drm_sysfb_device *sysfb;
	struct drm_device *dev;
	int width, height, stride;
	u16 width_mm = 0, height_mm = 0;
	struct device_node *panel_node;
	enum drm_panel_orientation orientation = DRM_MODE_PANEL_ORIENTATION_UNKNOWN;
	const struct drm_format_info *format;
	u64 size;
	struct resource *res, *mem = NULL;
	struct drm_plane *primary_plane;
	struct drm_crtc *crtc;
	struct drm_encoder *encoder;
	struct drm_connector *connector;
	unsigned long max_width, max_height;
	size_t nformats;
	u32 native_format;
	int ret;

	sdev = devm_drm_dev_alloc(&pdev->dev, drv, struct simpledrm_device, sysfb.dev);
	if (IS_ERR(sdev))
		return ERR_CAST(sdev);
	sysfb = &sdev->sysfb;
	dev = &sysfb->dev;
	platform_set_drvdata(pdev, sdev);

	/*
	 * Hardware settings
	 */

	ret = simpledrm_device_init_clocks(sdev);
	if (ret)
		return ERR_PTR(ret);
	ret = simpledrm_device_init_regulators(sdev);
	if (ret)
		return ERR_PTR(ret);
	ret = simpledrm_device_attach_genpd(sdev);
	if (ret)
		return ERR_PTR(ret);

	if (pd) {
		width = simplefb_get_width_pd(dev, pd);
		if (width < 0)
			return ERR_PTR(width);
		height = simplefb_get_height_pd(dev, pd);
		if (height < 0)
			return ERR_PTR(height);
		stride = simplefb_get_stride_pd(dev, pd);
		if (stride < 0)
			return ERR_PTR(stride);
		format = simplefb_get_format_pd(dev, pd);
		if (IS_ERR(format))
			return ERR_CAST(format);
	} else if (of_node) {
		width = simplefb_get_width_of(dev, of_node);
		if (width < 0)
			return ERR_PTR(width);
		height = simplefb_get_height_of(dev, of_node);
		if (height < 0)
			return ERR_PTR(height);
		stride = simplefb_get_stride_of(dev, of_node);
		if (stride < 0)
			return ERR_PTR(stride);
		format = simplefb_get_format_of(dev, of_node);
		if (IS_ERR(format))
			return ERR_CAST(format);
		mem = simplefb_get_memory_of(dev, of_node);
		if (IS_ERR(mem))
			return ERR_CAST(mem);
		panel_node = of_parse_phandle(of_node, "panel", 0);
		if (panel_node) {
			/*
			 * Ignore errors from parsing the physical panel
			 * size. Using the pre-initialized sizes of 0 will
			 * make drm_sysfb_mode() calculate a default physical
			 * size based on a resolution of 96 dpi.
			 */
			ret = simplefb_get_panel_width_mm_of(dev, panel_node);
			if (ret > 0)
				width_mm = ret;
			ret = simplefb_get_panel_height_mm_of(dev, panel_node);
			if (ret > 0)
				height_mm = ret;
			/*
			 * Ignore errors from parsing the panel orientation. With
			 * the orientation initialized to UNKNOWN, the connector
			 * helpers will do the right thing.
			 */
			drm_of_get_panel_orientation(panel_node, &orientation);
			of_node_put(panel_node);
		}
	} else {
		drm_err(dev, "no simplefb configuration found\n");
		return ERR_PTR(-ENODEV);
	}
	if (!stride) {
		u64 pitch = drm_format_info_min_pitch(format, 0, width);

		if (drm_WARN_ON(dev, !pitch)) {
			return ERR_PTR(-EINVAL); /* driver bug */
		} else if (pitch > INT_MAX) {
			drm_warn(dev, "stride of %llu exceeds maximum\n", pitch);
			return ERR_PTR(-EINVAL);
		}
		stride = pitch;
	}
	if (check_mul_overflow(height, stride, &size)) {
		drm_err(dev, "framebuffer size exceeds maximum\n");
		return ERR_PTR(-EINVAL);
	}
	if (ALIGN(size, PAGE_SIZE) < PAGE_SIZE) {
		drm_err(dev, "page-aligned framebuffer exceeds maximum\n");
		return ERR_PTR(-EINVAL);
	}

	sdev->scan_width = width;
	sdev->scan_height = height;
	if (of_node)
		of_property_read_u32(of_node, "rotation", &sdev->rotation);
	if (sdev->rotation != 0 && sdev->rotation != 90 && sdev->rotation != 270) {
		drm_warn(dev, "rotation %u is not 0, 90 or 270; ignored\n", sdev->rotation);
		sdev->rotation = 0;
	}
	if (sdev->rotation && format->format != DRM_FORMAT_XRGB8888 &&
	    format->format != DRM_FORMAT_ARGB8888) {
		drm_warn(dev, "rotation needs a 32-bit RGB scanout; ignored\n");
		sdev->rotation = 0;
	}
	if (sdev->rotation) {
		struct drm_display_mode *m = sdev->rot_modes;

		sdev->tile = devm_kmalloc_array(&pdev->dev, SIMPLEDRM_TILE * SIMPLEDRM_TILE,
						sizeof(u32), GFP_KERNEL);
		sdev->row = devm_kmalloc_array(&pdev->dev, max(width, height), sizeof(u32),
					       GFP_KERNEL);
		if (!sdev->row)
			return ERR_PTR(-ENOMEM);
		/* the scanout's own shape, then both shapes at half size */
		*m++ = drm_sysfb_mode(width, height, width_mm, height_mm);
		if (!(width % 2) && !(height % 2)) {
			*m++ = drm_sysfb_mode(height / 2, width / 2, height_mm, width_mm);
			*m++ = drm_sysfb_mode(width / 2, height / 2, width_mm, height_mm);
		}
		sdev->rot_mode_count = m - sdev->rot_modes;
		swap(width, height);
		swap(width_mm, height_mm);
		drm_info(dev, "scanout %ux%u turned %u degrees: presenting %dx%d\n",
			 sdev->scan_width, sdev->scan_height, sdev->rotation, width, height);
	}

	sysfb->fb_mode = drm_sysfb_mode(width, height, width_mm, height_mm);
	sysfb->fb_format = format;
	sysfb->fb_pitch = stride;
	/* no alternate cadences on a turned scanout */
	if (!sdev->rotation)
		simpledrm_h9g_init(sdev);

	drm_dbg(dev, "display mode={" DRM_MODE_FMT "}\n", DRM_MODE_ARG(&sysfb->fb_mode));
	drm_dbg(dev, "framebuffer format=%p4cc, size=%dx%d, stride=%d byte\n",
		&format->format, width, height, stride);

	/*
	 * Memory management
	 */

	if (mem) {
		void *screen_base;

		ret = devm_aperture_acquire_for_platform_device(pdev, mem->start,
								resource_size(mem));
		if (ret) {
			drm_err(dev, "could not acquire memory range %pr: %d\n", mem, ret);
			return ERR_PTR(ret);
		}

		drm_dbg(dev, "using system memory framebuffer at %pr\n", mem);

		if (size > resource_size(mem)) {
			drm_err(dev,
				"framebuffer size of %llu exceeds memory range %pr\n",
				size, mem);
			return ERR_PTR(-EINVAL);
		}

		screen_base = devm_memremap(dev->dev, mem->start, resource_size(mem), MEMREMAP_WC);
		if (IS_ERR(screen_base))
			return screen_base;

		iosys_map_set_vaddr(&sysfb->fb_addr, screen_base);
	} else {
		void __iomem *screen_base;

		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (!res)
			return ERR_PTR(-EINVAL);

		ret = devm_aperture_acquire_for_platform_device(pdev, res->start,
								resource_size(res));
		if (ret) {
			drm_err(dev, "could not acquire memory range %pr: %d\n", res, ret);
			return ERR_PTR(ret);
		}

		drm_dbg(dev, "using I/O memory framebuffer at %pr\n", res);

		mem = devm_request_mem_region(&pdev->dev, res->start, resource_size(res),
					      drv->name);
		if (!mem) {
			/*
			 * We cannot make this fatal. Sometimes this comes from magic
			 * spaces our resource handlers simply don't know about. Use
			 * the I/O-memory resource as-is and try to map that instead.
			 */
			drm_warn(dev, "could not acquire memory region %pr\n", res);
			mem = res;
		}

		if (size > resource_size(mem)) {
			drm_err(dev,
				"framebuffer size of %llu exceeds memory range %pr\n",
				size, mem);
			return ERR_PTR(-EINVAL);
		}

		screen_base = devm_ioremap_wc(&pdev->dev, mem->start, resource_size(mem));
		if (!screen_base)
			return ERR_PTR(-ENOMEM);

		iosys_map_set_vaddr_iomem(&sysfb->fb_addr, screen_base);
		sysfb->fb_addr_wc = true;
	}

	/*
	 * Modesetting
	 */

	ret = drmm_mode_config_init(dev);
	if (ret)
		return ERR_PTR(ret);

	max_width = max_t(unsigned long, width, DRM_SHADOW_PLANE_MAX_WIDTH);
	max_height = max_t(unsigned long, height, DRM_SHADOW_PLANE_MAX_HEIGHT);

	dev->mode_config.min_width = width;
	dev->mode_config.max_width = max_width;
	dev->mode_config.min_height = height;
	dev->mode_config.max_height = max_height;
	if (sdev->rotation) {
		/* every shape and size offered */
		unsigned int shrink = sdev->rot_mode_count > 1 ? 2 : 1;

		dev->mode_config.min_width = min(width, height) / shrink;
		dev->mode_config.min_height = min(width, height) / shrink;
		dev->mode_config.max_width = max_t(unsigned long, max(width, height),
						   DRM_SHADOW_PLANE_MAX_WIDTH);
		dev->mode_config.max_height = max_t(unsigned long, max(width, height),
						    DRM_SHADOW_PLANE_MAX_HEIGHT);
	}
	dev->mode_config.preferred_depth = format->depth;
	dev->mode_config.funcs = &simpledrm_mode_config_funcs;

	/* Primary plane */

	/*
	 * A client's XRGB2101010 would be full-range sRGB, which a linear
	 * extended-range framebuffer shows with crushed blacks and clipped
	 * whites, so there only XRGB8888 is offered, and converted.
	 */
	native_format = format->format;
	if (of_node && format->format == DRM_FORMAT_XRGB2101010 &&
	    of_property_read_bool(of_node, "apple,extended-range-linear")) {
		sysfb->fb_apple_linear = true;
		native_format = DRM_FORMAT_XRGB8888;
		dev->mode_config.preferred_depth = 24;
	}

	if (sdev->rotation) {
		/* the turned copy takes the scanout's format only */
		sdev->formats[0] = native_format;
		nformats = 1;
	} else {
		nformats = drm_sysfb_build_fourcc_list(dev, &native_format, 1,
						       sdev->formats,
						       ARRAY_SIZE(sdev->formats));
	}

	primary_plane = &sdev->primary_plane;
	ret = drm_universal_plane_init(dev, primary_plane, 0, &simpledrm_primary_plane_funcs,
				       sdev->formats, nformats,
				       simpledrm_primary_plane_format_modifiers,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ERR_PTR(ret);
	drm_plane_helper_add(primary_plane, sdev->rotation ?
			     &simpledrm_rot_primary_plane_helper_funcs :
			     &simpledrm_primary_plane_helper_funcs);
	drm_plane_enable_fb_damage_clips(primary_plane);

	/* CRTC */

	crtc = &sdev->crtc;
	ret = drm_crtc_init_with_planes(dev, crtc, primary_plane, NULL,
					&simpledrm_crtc_funcs, NULL);
	if (ret)
		return ERR_PTR(ret);
	drm_crtc_helper_add(crtc, sdev->rotation ? &simpledrm_rot_crtc_helper_funcs :
			    sdev->h9g ? &simpledrm_h9g_crtc_helper_funcs :
					&simpledrm_crtc_helper_funcs);

	/* Encoder */

	encoder = &sdev->encoder;
	ret = drm_encoder_init(dev, encoder, &simpledrm_encoder_funcs,
			       DRM_MODE_ENCODER_NONE, NULL);
	if (ret)
		return ERR_PTR(ret);
	encoder->possible_crtcs = drm_crtc_mask(crtc);

	/* Connector */

	connector = &sdev->connector;
	ret = drm_connector_init(dev, connector, &simpledrm_connector_funcs,
				 DRM_MODE_CONNECTOR_Unknown);
	if (ret)
		return ERR_PTR(ret);
	drm_connector_helper_add(connector, sdev->rotation ?
				 &simpledrm_rot_connector_helper_funcs :
				 sdev->h9g ? &simpledrm_h9g_connector_helper_funcs :
					     &simpledrm_connector_helper_funcs);
	drm_connector_set_panel_orientation_with_quirk(connector, orientation,
						       width, height);

	ret = drm_connector_attach_encoder(connector, encoder);
	if (ret)
		return ERR_PTR(ret);

	ret = drm_vblank_init(dev, 1);
	if (ret)
		return ERR_PTR(ret);

	drm_mode_config_reset(dev);

	return sdev;
}

/*
 * DRM driver
 */

static int simpledrm_dumb_create(struct drm_file *file, struct drm_device *dev,
				 struct drm_mode_create_dumb *args)
{
	int ret;

	/*
	 * Align scanlines to 64 bytes so that importers with pitch constraints
	 * can use dumb buffers.
	 */
	ret = drm_mode_size_dumb(dev, args, SZ_64, 0);
	if (ret)
		return ret;

	return drm_gem_shmem_create_with_handle(file, dev, args->size, &args->handle);
}

DEFINE_DRM_GEM_FOPS(simpledrm_fops);

static struct drm_driver simpledrm_driver = {
	.gem_prime_import	= drm_gem_shmem_prime_import_no_map,
	.dumb_create		= simpledrm_dumb_create,
	DRM_FBDEV_SHMEM_DRIVER_OPS,
	.name			= DRIVER_NAME,
	.desc			= DRIVER_DESC,
	.major			= DRIVER_MAJOR,
	.minor			= DRIVER_MINOR,
	.driver_features	= DRIVER_ATOMIC | DRIVER_GEM | DRIVER_MODESET,
	.fops			= &simpledrm_fops,
};

/*
 * Platform driver
 */

static int simpledrm_pm_suspend(struct device *dev)
{
	struct simpledrm_device *sdev = dev_get_drvdata(dev);
	struct drm_device *drm = &sdev->sysfb.dev;
	int ret;

	ret = drm_mode_config_helper_suspend(drm);
	if (ret)
		return ret;

	simpledrm_device_suspend_regulators(sdev);

	return 0;
}

static int simpledrm_pm_resume(struct device *dev)
{
	struct simpledrm_device *sdev = dev_get_drvdata(dev);
	struct drm_device *drm = &sdev->sysfb.dev;

	simpledrm_device_resume_regulators(sdev);

	return drm_mode_config_helper_resume(drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(simpledrm_pm_ops, simpledrm_pm_suspend, simpledrm_pm_resume);

static int simpledrm_probe(struct platform_device *pdev)
{
	struct simpledrm_device *sdev;
	struct drm_sysfb_device *sysfb;
	struct drm_device *dev;
	int ret;

	sdev = simpledrm_device_create(&simpledrm_driver, pdev);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	sysfb = &sdev->sysfb;
	dev = &sysfb->dev;

	ret = drm_dev_register(dev, 0);
	if (ret)
		return ret;

	drm_client_setup(dev, sdev->sysfb.fb_format);

	return 0;
}

static void simpledrm_remove(struct platform_device *pdev)
{
	struct simpledrm_device *sdev = platform_get_drvdata(pdev);
	struct drm_device *dev = &sdev->sysfb.dev;

	drm_dev_unplug(dev);
	drm_atomic_helper_shutdown(dev);
}

static void simpledrm_shutdown(struct platform_device *pdev)
{
	struct simpledrm_device *sdev = platform_get_drvdata(pdev);
	struct drm_device *dev = &sdev->sysfb.dev;

	drm_dev_unplug(dev);
	drm_atomic_helper_shutdown(dev);
	if (sdev->h9g)
		simpledrm_h9g_restore(sdev);
}

static const struct of_device_id simpledrm_of_match_table[] = {
	{ .compatible = "simple-framebuffer", },
	{ },
};
MODULE_DEVICE_TABLE(of, simpledrm_of_match_table);

static struct platform_driver simpledrm_platform_driver = {
	.driver = {
		.name = "simple-framebuffer", /* connect to sysfb */
		.of_match_table = simpledrm_of_match_table,
		.pm = pm_sleep_ptr(&simpledrm_pm_ops),
	},
	.probe = simpledrm_probe,
	.remove = simpledrm_remove,
	.shutdown = simpledrm_shutdown,
};

module_platform_driver(simpledrm_platform_driver);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL v2");
