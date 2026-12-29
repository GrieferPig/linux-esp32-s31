// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple AOP "SPUApp" service: the iPhone 7's loudspeaker helpers
 *
 * On the iPhone 7 the Always-On Processor's firmware owns two lines of the
 * loudspeaker path and two of its three amplifiers. Its SPUApp service
 * takes them as properties:
 *
 *   0xd0  the 12 MHz MCLK of the top amplifier and the Maggie FPGA (u32 1, 0)
 *   0xd1  the Maggie FPGA's enable (u32 1, 0)
 *   0xd2  the power state of an amplifier the AOP drives: its name in 16
 *         bytes, then the state (0 off, 1 standby, 2 play, 3 play with
 *         voltage and current sense)
 *   0xd3  that amplifier's configuration: its name, a length byte and up to
 *         64 bytes
 *
 * The AOP drives the bottom speaker's amplifier ("btmspk") and the Taptic
 * Engine's ("arc"), CS35L25s on its own I2C bus. Each gets its 20-byte
 * configuration from Apple's device tree (the SPUApp node's
 * spkamp-config_btmspk and spkamp-config_arc) when the driver probes. A state
 * change answers 0xe00002d5 (busy) while the amplifier ramps, and reading the
 * property back gives the result once it is done.
 *
 * The firmware stores a configuration and writes it to the amplifier only when
 * it switches that amplifier on from "off"; for one that is already on, the
 * new configuration has no effect. Other services of the AOP switch the
 * amplifiers on as well: the one of the solid-state Home button holds both in
 * standby while a finger is on the button.
 *
 * The firmware stops (and the AOP has to be restarted) on an "off" for a
 * line that is not on. The two lines are therefore clocks, whose counts the
 * clock framework keeps.
 */

#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aop.h>
#include <linux/soc/apple/aop-spuapp.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <sound/soc.h>

#define SPUAPP_PROP_MCLK		0xd0
#define SPUAPP_PROP_MAGGIE		0xd1
#define SPUAPP_PROP_AMP_STATE		0xd2
#define SPUAPP_PROP_AMP_CONFIG		0xd3

#define SPUAPP_GET_PROPERTY		0xa	/* EPIC subtype, next to APPLE_AOP_SET_PROPERTY */
#define SPUAPP_AMP_NAME_LEN		16
#define SPUAPP_AMP_CONFIG_MAX		64
#define SPUAPP_IORETURN_BUSY		0xe00002d5
#define SPUAPP_STATE_POLLS		20
#define SPUAPP_STATE_POLL_MS		10
#define SPUAPP_MCLK_RATE		12000000

struct apple_spuapp_clk {
	struct clk_hw hw;
	struct apple_spuapp *sp;
	u32 prop;
	unsigned long rate;
};

struct apple_spuapp_amp {
	const char *name;
	const char *prop;		/* its configuration in the device tree */
	u8 cfg[SPUAPP_AMP_CONFIG_MAX];
	int len;			/* 0: none */
	bool configured;
};

struct apple_spuapp {
	struct device *dev;
	struct apple_aop_service service;
	struct mutex amp_lock;		/* the amplifiers' configuration, a state change */
	struct apple_spuapp_amp amps[2];
	struct apple_spuapp_clk clk[2];
	struct clk_hw_onecell_data *clk_data;
};

/* A property set: 0 and the service's IOReturn in @status, or an error */
static int spuapp_set(struct apple_spuapp *sp, u32 prop, const void *val, size_t len,
		      u32 *status)
{
	u8 buf[8 + SPUAPP_AMP_NAME_LEN + 1 + SPUAPP_AMP_CONFIG_MAX];

	if (len > sizeof(buf) - 8)
		return -EINVAL;
	put_unaligned_le32(0, buf);
	put_unaligned_le32(prop, buf + 4);
	memcpy(buf + 8, val, len);
	return apple_aop_call_status(&sp->service, APPLE_AOP_SET_PROPERTY, buf, 8 + len,
				     NULL, 0, status);
}

static int spuapp_get(struct apple_spuapp *sp, u32 prop, void *out, size_t len, u32 *status)
{
	u8 buf[8];

	put_unaligned_le32(0, buf);
	put_unaligned_le32(prop, buf + 4);
	return apple_aop_call_status(&sp->service, SPUAPP_GET_PROPERTY, buf, sizeof(buf),
				     out, len, status);
}

static struct apple_spuapp_clk *to_spuapp_clk(struct clk_hw *hw)
{
	return container_of(hw, struct apple_spuapp_clk, hw);
}

static int spuapp_line(struct apple_spuapp_clk *c, bool on)
{
	__le32 val = cpu_to_le32(on);
	u32 status = 0;
	int ret;

	ret = spuapp_set(c->sp, c->prop, &val, sizeof(val), &status);
	if (!ret && status)
		ret = -EIO;
	if (ret)
		dev_err(c->sp->dev, "%s %s: %d (status %#x)\n", clk_hw_get_name(&c->hw),
			on ? "on" : "off", ret, status);
	return ret;
}

static int spuapp_clk_prepare(struct clk_hw *hw)
{
	return spuapp_line(to_spuapp_clk(hw), true);
}

static void spuapp_clk_unprepare(struct clk_hw *hw)
{
	spuapp_line(to_spuapp_clk(hw), false);
}

static unsigned long spuapp_clk_recalc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	return to_spuapp_clk(hw)->rate;
}

static const struct clk_ops spuapp_clk_ops = {
	.prepare = spuapp_clk_prepare,
	.unprepare = spuapp_clk_unprepare,
	.recalc_rate = spuapp_clk_recalc_rate,
};

/* Under amp_lock */
static int spuapp_amp_configure(struct apple_spuapp *sp, struct apple_spuapp_amp *amp)
{
	u8 val[SPUAPP_AMP_NAME_LEN + 1 + SPUAPP_AMP_CONFIG_MAX] = {};
	u32 status = 0;
	int ret;

	strscpy(val, amp->name, SPUAPP_AMP_NAME_LEN);
	val[SPUAPP_AMP_NAME_LEN] = amp->len;
	memcpy(val + SPUAPP_AMP_NAME_LEN + 1, amp->cfg, amp->len);
	ret = spuapp_set(sp, SPUAPP_PROP_AMP_CONFIG, val, SPUAPP_AMP_NAME_LEN + 1 + amp->len,
			 &status);
	if (!ret && status) {
		dev_err(sp->dev, "amplifier %s configuration: status %#x\n", amp->name, status);
		ret = -EIO;
	}
	amp->configured = !ret;
	return ret;
}

int apple_spuapp_amp_state(struct apple_spuapp *sp, const char *amp, u8 state)
{
	u8 val[SPUAPP_AMP_NAME_LEN + 1] = {}, out[SPUAPP_AMP_NAME_LEN + 1];
	u32 status = 0;
	unsigned int i;
	int ret = 0;

	strscpy(val, amp, SPUAPP_AMP_NAME_LEN);
	val[SPUAPP_AMP_NAME_LEN] = state;

	mutex_lock(&sp->amp_lock);
	for (i = 0; i < ARRAY_SIZE(sp->amps); i++)
		if (!strcmp(sp->amps[i].name, amp))
			break;
	if (i == ARRAY_SIZE(sp->amps)) {
		ret = -EINVAL;
	} else if (state != APPLE_SPUAPP_AMP_OFF && sp->amps[i].len &&
		   !sp->amps[i].configured) {
		ret = spuapp_amp_configure(sp, &sp->amps[i]);
	}
	if (!ret)
		ret = spuapp_set(sp, SPUAPP_PROP_AMP_STATE, val, sizeof(val), &status);
	for (i = 0; !ret && status == SPUAPP_IORETURN_BUSY && i < SPUAPP_STATE_POLLS; i++) {
		msleep(SPUAPP_STATE_POLL_MS);
		ret = spuapp_get(sp, SPUAPP_PROP_AMP_STATE, out, sizeof(out), &status);
	}
	mutex_unlock(&sp->amp_lock);
	if (ret)
		return ret;
	if (status) {
		dev_err(sp->dev, "amplifier %s state %u: %s %#x\n", amp, state,
			status == SPUAPP_IORETURN_BUSY ? "still busy," : "status", status);
		return status == SPUAPP_IORETURN_BUSY ? -ETIMEDOUT : -EIO;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_spuapp_amp_state);

/* The AOP uses the amplifiers' bus for their configuration and state changes. */
void apple_spuapp_i2c_lock(struct apple_spuapp *sp)
{
	mutex_lock(&sp->amp_lock);
}
EXPORT_SYMBOL_GPL(apple_spuapp_i2c_lock);

void apple_spuapp_i2c_unlock(struct apple_spuapp *sp)
{
	mutex_unlock(&sp->amp_lock);
}
EXPORT_SYMBOL_GPL(apple_spuapp_i2c_unlock);

static void spuapp_put(void *data)
{
	put_device(data);
}

struct apple_spuapp *devm_apple_spuapp_get(struct device *dev)
{
	struct platform_device *pdev;
	struct device_node *np;
	struct apple_spuapp *sp;
	int ret;

	np = of_parse_phandle(dev->of_node, "apple,spuapp", 0);
	if (!np)
		return ERR_PTR(-ENODEV);
	/* The AOP registers the device once its firmware announced the service. */
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	ret = devm_add_action_or_reset(dev, spuapp_put, &pdev->dev);
	if (ret)
		return ERR_PTR(ret);

	sp = platform_get_drvdata(pdev);
	if (!sp)
		return ERR_PTR(-EPROBE_DEFER);
	/* Unbind the consumer before the service goes away. */
	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return ERR_PTR(-EINVAL);
	return sp;
}
EXPORT_SYMBOL_GPL(devm_apple_spuapp_get);

#if IS_REACHABLE(CONFIG_SND_SOC)
/*
 * The iPhone 8's bottom speaker amplifier listens on the bus of the CS42L75
 * codec, next to the top one; a speaker card takes it as a codec DAI (the
 * node's #sound-dai-cells) and the stream switches it on.
 */
static int spuapp_btm_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kcontrol,
			    int event)
{
	struct apple_spuapp *sp =
		snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));

	if (SND_SOC_DAPM_EVENT_ON(event))
		return apple_spuapp_amp_state(sp, "btmspk", APPLE_SPUAPP_AMP_PLAY);
	apple_spuapp_amp_state(sp, "btmspk", APPLE_SPUAPP_AMP_OFF);
	return 0;
}

static const struct snd_soc_dapm_widget spuapp_btm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("RX", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUT_DRV_E("Bottom Amp", SND_SOC_NOPM, 0, 0, NULL, 0, spuapp_btm_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route spuapp_btm_routes[] = {
	{ "Bottom Amp", NULL, "RX" },
	{ "SPK", NULL, "Bottom Amp" },
};

/* The actuator shares the codec bus, but must stay off for normal playback. */
static int spuapp_arc_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct apple_spuapp *sp = snd_soc_component_get_drvdata(component);

	if (SND_SOC_DAPM_EVENT_ON(event))
		return apple_spuapp_amp_state(sp, "arc", APPLE_SPUAPP_AMP_PLAY);

	return apple_spuapp_amp_state(sp, "arc", APPLE_SPUAPP_AMP_OFF);
}

static const struct snd_kcontrol_new spuapp_arc_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_soc_dapm_widget spuapp_arc_widgets[] = {
	SND_SOC_DAPM_SWITCH("Haptics", SND_SOC_NOPM, 0, 0, &spuapp_arc_switch),
	SND_SOC_DAPM_OUT_DRV_E("Haptic Amp", SND_SOC_NOPM, 0, 0, NULL, 0, spuapp_arc_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("HAPTIC"),
};

static const struct snd_soc_dapm_route spuapp_arc_routes[] = {
	{ "Haptics", "Switch", "RX" },
	{ "Haptic Amp", NULL, "Haptics" },
	{ "HAPTIC", NULL, "Haptic Amp" },
};

static int spuapp_amp_probe(struct snd_soc_component *component)
{
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(component);
	int ret;

	if (!of_property_present(component->dev->of_node, "apple,arc-config"))
		return 0;

	ret = snd_soc_dapm_new_controls(dapm, spuapp_arc_widgets, ARRAY_SIZE(spuapp_arc_widgets));
	if (ret)
		return ret;

	return snd_soc_dapm_add_routes(dapm, spuapp_arc_routes, ARRAY_SIZE(spuapp_arc_routes));
}

static const struct snd_soc_component_driver spuapp_btm_component = {
	.probe = spuapp_amp_probe,
	.dapm_widgets = spuapp_btm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(spuapp_btm_widgets),
	.dapm_routes = spuapp_btm_routes,
	.num_dapm_routes = ARRAY_SIZE(spuapp_btm_routes),
};

/* The amplifier's slot is in its configuration, which the AOP applies */
static struct snd_soc_dai_driver spuapp_btm_dai = {
	.name = "spuapp-btmspk",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 16,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

static int spuapp_register_amp(struct device *dev)
{
	if (!of_property_present(dev->of_node, "#sound-dai-cells"))
		return 0;
	return devm_snd_soc_register_component(dev, &spuapp_btm_component, &spuapp_btm_dai, 1);
}
#else
static int spuapp_register_amp(struct device *dev)
{
	return 0;
}
#endif

static int apple_spuapp_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	static const struct {
		const char *name;
		u32 prop;
		unsigned long rate;
	} lines[] = {
		[APPLE_SPUAPP_CLK_MCLK] = { "mclk", SPUAPP_PROP_MCLK, SPUAPP_MCLK_RATE },
		[APPLE_SPUAPP_CLK_MAGGIE] = { "maggie", SPUAPP_PROP_MAGGIE, 0 },
	};
	struct device *dev = &pdev->dev;
	struct apple_spuapp *sp;
	unsigned int i;
	int ret;

	if (!service)
		return -ENODEV;

	sp = devm_kzalloc(dev, sizeof(*sp), GFP_KERNEL);
	if (!sp)
		return -ENOMEM;
	sp->dev = dev;
	sp->service = *service;
	mutex_init(&sp->amp_lock);

	sp->amps[0] = (struct apple_spuapp_amp){ .name = "btmspk", .prop = "apple,btmspk-config" };
	sp->amps[1] = (struct apple_spuapp_amp){ .name = "arc", .prop = "apple,arc-config" };
	for (i = 0; i < ARRAY_SIZE(sp->amps); i++) {
		struct apple_spuapp_amp *amp = &sp->amps[i];

		amp->len = of_property_count_u8_elems(dev->of_node, amp->prop);
		if (amp->len == -EINVAL) {
			amp->len = 0;	/* no configuration */
			continue;
		}
		if (amp->len <= 0 || amp->len > SPUAPP_AMP_CONFIG_MAX)
			return dev_err_probe(dev, -EINVAL, "%s\n", amp->prop);
		of_property_read_u8_array(dev->of_node, amp->prop, amp->cfg, amp->len);

		/*
		 * Now, before another service of the AOP switches the amplifier
		 * on. If it fails, the first state change tries again.
		 */
		mutex_lock(&sp->amp_lock);
		ret = spuapp_amp_configure(sp, amp);
		mutex_unlock(&sp->amp_lock);
		if (ret)
			dev_warn(dev, "amplifier %s not configured yet: %d\n", amp->name, ret);
	}

	sp->clk_data = devm_kzalloc(dev, struct_size(sp->clk_data, hws, ARRAY_SIZE(lines)),
				    GFP_KERNEL);
	if (!sp->clk_data)
		return -ENOMEM;
	sp->clk_data->num = ARRAY_SIZE(lines);

	for (i = 0; i < ARRAY_SIZE(lines); i++) {
		struct clk_init_data init = { .ops = &spuapp_clk_ops };
		struct apple_spuapp_clk *c = &sp->clk[i];

		init.name = devm_kasprintf(dev, GFP_KERNEL, "%s-%s", dev_name(dev),
					   lines[i].name);
		if (!init.name)
			return -ENOMEM;
		c->sp = sp;
		c->prop = lines[i].prop;
		c->rate = lines[i].rate;
		c->hw.init = &init;
		ret = devm_clk_hw_register(dev, &c->hw);
		if (ret)
			return dev_err_probe(dev, ret, "%s clock\n", lines[i].name);
		sp->clk_data->hws[i] = &c->hw;
	}

	platform_set_drvdata(pdev, sp);
	ret = spuapp_register_amp(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the amplifier\n");
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, sp->clk_data);
}

static const struct of_device_id apple_spuapp_of_match[] = {
	{ .compatible = "apple,t8010-aop-spuapp" },
	{ .compatible = "apple,t8015-aop-spuapp" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_spuapp_of_match);

static struct platform_driver apple_spuapp_driver = {
	.driver = {
		.name = "apple-aop-spuapp",
		.of_match_table = apple_spuapp_of_match,
	},
	.probe = apple_spuapp_probe,
};
module_platform_driver(apple_spuapp_driver);

MODULE_DESCRIPTION("Apple AOP SPUApp service (iPhone 7 loudspeaker path)");
MODULE_LICENSE("Dual MIT/GPL");
