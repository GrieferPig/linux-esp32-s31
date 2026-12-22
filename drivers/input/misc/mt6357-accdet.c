// SPDX-License-Identifier: GPL-2.0
/*
 * Headset jack plug detection of the MediaTek MT6357 PMIC (ACCDET, EINT0).
 *
 * Ported from the Amazon onyx (MT8168) vendor 4.14 kernel,
 * drivers/misc/mediatek/accdet/mt6357/accdet.c, as built there
 * (CONFIG_ACCDET_EINT_IRQ, CONFIG_ACCDET_SUPPORT_EINT0, software mode):
 * the PMIC's EINT0 follows the jack's detect switch; its interrupt is level
 * triggered, and the driver flips the polarity after each event. Only plug
 * in and out are reported (SW_HEADPHONE_INSERT, SW_JACK_PHYSICAL_INSERT);
 * the ACCDET comparator (microphone, buttons) is left out.
 *
 * It is an ASoC component too, for the sound card's "mediatek,accdet": user
 * space sound servers take the jack from the card's control, not from the
 * input device.
 */
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <sound/jack.h>
#include <sound/soc.h>

/* The vendor kernel's reg_accdet.h */
#define AUD_TOP_CKPDN_CON0		0x208c
#define  RG_ACCDET_CK_PDN		BIT(0)
#define AUD_TOP_RST_CON0		0x209a
#define  RG_ACCDET_RST			BIT(1)
#define AUDENC_ANA_CON6			0x2194
#define  RG_AUDSPARE_FSTDSCHRG		(BIT(7) | BIT(5))
#define AUDENC_ANA_CON10		0x219c
#define  RG_ACCDET_MODE_ANA10_MODE1	0x0c07
#define ACCDET_CTRL			0x230a
#define  ACCDET_EINT0_EN		BIT(2)
#define ACCDET_STATE_SWCTRL		0x230c
#define  ACCDET_EINT0_PWM_EN		BIT(3)
#define  ACCDET_EINT0_PWM_IDLE		BIT(11)
#define ACCDET_IRQ_STS			0x2320
#define  ACCDET_EINT0_IRQ		BIT(2)
#define  ACCDET_EINT0_IRQ_CLR		BIT(10)
#define  ACCDET_EINT0_IRQ_POL		BIT(14)
#define ACCDET_EINT0_CTL		0x2326
#define  ACCDET_EINT0_DEB_MASK		GENMASK(6, 3)
#define  ACCDET_EINT0_DEB_OUT_012	(0x1 << 3)
#define  ACCDET_EINT0_DEB_IN_256	(0xe << 3)
#define  ACCDET_EINT0_PWM_MASK		(GENMASK(10, 8) | GENMASK(13, 12))
#define  ACCDET_EINT0_PWM		((0x6 << 8) | (0x2 << 12))
#define ACCDET_HW_MODE_DFF		0x2338
#define  ACCDET_HWMODE_SEL		BIT(2)
#define  ACCDET_FAST_DISCHARGE		BIT(4)

struct mt6357_accdet {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct mutex lock;	/* plugged and jack */
	struct snd_soc_jack *jack;
	bool plugged;
};

static void mt6357_accdet_report(struct mt6357_accdet *accdet)
{
	input_report_switch(accdet->input, SW_HEADPHONE_INSERT, accdet->plugged);
	input_report_switch(accdet->input, SW_JACK_PHYSICAL_INSERT, accdet->plugged);
	input_sync(accdet->input);
	if (accdet->jack)
		snd_soc_jack_report(accdet->jack,
				    accdet->plugged ? SND_JACK_HEADPHONE : 0,
				    SND_JACK_HEADPHONE);
}

static int mt6357_accdet_set_jack(struct snd_soc_component *component,
				  struct snd_soc_jack *jack, void *data)
{
	struct mt6357_accdet *accdet = snd_soc_component_get_drvdata(component);

	guard(mutex)(&accdet->lock);
	accdet->jack = jack;
	mt6357_accdet_report(accdet);
	return 0;
}

static void mt6357_accdet_component_remove(struct snd_soc_component *component)
{
	struct mt6357_accdet *accdet = snd_soc_component_get_drvdata(component);

	guard(mutex)(&accdet->lock);
	accdet->jack = NULL;
}

static const struct snd_soc_component_driver mt6357_accdet_component = {
	.name = "mt6357-accdet",
	.set_jack = mt6357_accdet_set_jack,
	.remove = mt6357_accdet_component_remove,
};

static irqreturn_t mt6357_accdet_eint0(int irq, void *data)
{
	struct mt6357_accdet *accdet = data;
	struct regmap *map = accdet->regmap;
	unsigned int sts;
	int ret;

	if (regmap_read(map, ACCDET_IRQ_STS, &sts) || !(sts & ACCDET_EINT0_IRQ))
		return IRQ_NONE;

	guard(mutex)(&accdet->lock);
	accdet->plugged = !accdet->plugged;
	/*
	 * The EINT is active low (stock headset-eint-level-pol 8): wait for
	 * the other level now (eint_polarity_reverse()).
	 */
	regmap_update_bits(map, ACCDET_IRQ_STS, ACCDET_EINT0_IRQ_POL,
			   accdet->plugged ? ACCDET_EINT0_IRQ_POL : 0);
	/* clear_accdet_eint(), clear_accdet_eint_check() */
	regmap_set_bits(map, ACCDET_IRQ_STS, ACCDET_EINT0_IRQ_CLR);
	ret = regmap_read_poll_timeout(map, ACCDET_IRQ_STS, sts,
				       !(sts & ACCDET_EINT0_IRQ), 10, 400);
	if (ret)
		dev_warn(accdet->dev, "EINT0 did not clear: %#x\n", sts);
	regmap_clear_bits(map, ACCDET_IRQ_STS, ACCDET_EINT0_IRQ_CLR);
	/* pmic_eint_queue_work(): a short debounce for plug out, long for in */
	regmap_update_bits(map, ACCDET_EINT0_CTL, ACCDET_EINT0_DEB_MASK,
			   accdet->plugged ? ACCDET_EINT0_DEB_OUT_012 :
					     ACCDET_EINT0_DEB_IN_256);

	dev_info(accdet->dev, "jack %s\n", accdet->plugged ? "in" : "out");
	mt6357_accdet_report(accdet);
	return IRQ_HANDLED;
}

/* accdet_init_once(), the EINT0 part */
static void mt6357_accdet_hw_init(struct mt6357_accdet *accdet)
{
	struct regmap *map = accdet->regmap;

	regmap_clear_bits(map, AUD_TOP_CKPDN_CON0, RG_ACCDET_CK_PDN);
	regmap_set_bits(map, AUD_TOP_RST_CON0, RG_ACCDET_RST);
	regmap_clear_bits(map, AUD_TOP_RST_CON0, RG_ACCDET_RST);

	/*
	 * Analog part: ACC mode (stock accdet-mic-mode 1), which also sets up
	 * the EINT comparator, and analog fast discharge, as the vendor kernel
	 * (without it EINT0 fired once and never again, test 188).
	 */
	regmap_set_bits(map, AUDENC_ANA_CON10, RG_ACCDET_MODE_ANA10_MODE1);
	regmap_set_bits(map, AUDENC_ANA_CON6, RG_AUDSPARE_FSTDSCHRG);

	/* software mode */
	regmap_update_bits(map, ACCDET_HW_MODE_DFF,
			   ACCDET_HWMODE_SEL | ACCDET_FAST_DISCHARGE,
			   ACCDET_FAST_DISCHARGE);
	regmap_update_bits(map, ACCDET_EINT0_CTL,
			   ACCDET_EINT0_PWM_MASK | ACCDET_EINT0_DEB_MASK,
			   ACCDET_EINT0_PWM | ACCDET_EINT0_DEB_IN_256);
	regmap_set_bits(map, ACCDET_STATE_SWCTRL,
			ACCDET_EINT0_PWM_EN | ACCDET_EINT0_PWM_IDLE);
	/* Wait for plug in (low). */
	regmap_clear_bits(map, ACCDET_IRQ_STS, ACCDET_EINT0_IRQ_POL);
	regmap_set_bits(map, ACCDET_CTRL, ACCDET_EINT0_EN);
}

static void mt6357_accdet_hw_exit(void *data)
{
	struct mt6357_accdet *accdet = data;

	regmap_clear_bits(accdet->regmap, ACCDET_CTRL, ACCDET_EINT0_EN);
	regmap_clear_bits(accdet->regmap, ACCDET_STATE_SWCTRL,
			  ACCDET_EINT0_PWM_EN | ACCDET_EINT0_PWM_IDLE);
}

static int mt6357_accdet_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct mt6357_accdet *accdet;
	int irq, ret;

	accdet = devm_kzalloc(&pdev->dev, sizeof(*accdet), GFP_KERNEL);
	if (!accdet)
		return -ENOMEM;
	accdet->dev = &pdev->dev;
	accdet->regmap = chip->regmap;
	mutex_init(&accdet->lock);
	platform_set_drvdata(pdev, accdet);

	irq = platform_get_irq_byname(pdev, "eint0");
	if (irq < 0)
		return irq;

	accdet->input = devm_input_allocate_device(&pdev->dev);
	if (!accdet->input)
		return -ENOMEM;
	accdet->input->name = "ACCDET";
	accdet->input->id.bustype = BUS_HOST;
	input_set_capability(accdet->input, EV_SW, SW_HEADPHONE_INSERT);
	input_set_capability(accdet->input, EV_SW, SW_JACK_PHYSICAL_INSERT);
	ret = input_register_device(accdet->input);
	if (ret)
		return ret;
	mt6357_accdet_report(accdet);

	mt6357_accdet_hw_init(accdet);
	ret = devm_add_action_or_reset(&pdev->dev, mt6357_accdet_hw_exit, accdet);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL, mt6357_accdet_eint0,
					IRQF_ONESHOT, "mt6357-accdet", accdet);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "cannot request EINT0\n");

	return devm_snd_soc_register_component(&pdev->dev, &mt6357_accdet_component,
					       NULL, 0);
}

static const struct of_device_id mt6357_accdet_of_match[] = {
	{ .compatible = "mediatek,mt6357-accdet" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_accdet_of_match);

static struct platform_driver mt6357_accdet_driver = {
	.driver = {
		.name = "mt6357-accdet",
		.of_match_table = mt6357_accdet_of_match,
	},
	.probe = mt6357_accdet_probe,
};
module_platform_driver(mt6357_accdet_driver);

MODULE_DESCRIPTION("MediaTek MT6357 headset jack plug detection");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:mt6357-accdet");
