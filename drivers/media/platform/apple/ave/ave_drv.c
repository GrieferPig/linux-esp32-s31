// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple T8010 (A10) video encoder, AVE2, as a V4L2 stateful H.264 and HEVC
 * encoder.
 *
 * The encoder core is driven by Apple's firmware on a 32-bit ARM CPU of its
 * own (iOS's AppleAVE2 kext carries it; "apple/ave-t8010.bin" here). The AP
 * boots the CPU, talks to it over rings in shared memory (the protocol of the
 * H9 camera ISP's firmware) and hands it, per stream, the encoding parameters
 * and the SPS/PPS and slice header bits, which iOS's kext and user-space
 * encoder build; per picture, the frame, the references and the output
 * buffer. ave_hw.c does that, ave_v4l2.c the V4L2 side.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include "ave.h"

static int ave_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ave_dev *ave;
	int ret;

	ave = devm_kzalloc(dev, sizeof(*ave), GFP_KERNEL);
	if (!ave)
		return -ENOMEM;
	ave->dev = dev;
	platform_set_drvdata(pdev, ave);
	mutex_init(&ave->lock);

	ret = ave_hw_init(ave, pdev);
	if (ret)
		return ret;
	ret = ave_v4l2_register(ave);
	if (ret) {
		ave_hw_remove(ave);
		return ret;
	}
	return 0;
}

static void ave_remove(struct platform_device *pdev)
{
	struct ave_dev *ave = platform_get_drvdata(pdev);

	ave_v4l2_unregister(ave);
	ave_hw_remove(ave);
}

static int ave_suspend(struct device *dev)
{
	struct ave_dev *ave = dev_get_drvdata(dev);

	/* no new picture, the one running done, then the encoder off */
	v4l2_m2m_suspend(ave->m2m);
	cancel_delayed_work_sync(&ave->watchdog);
	ave_hw_suspend(ave);
	return 0;
}

static int ave_resume(struct device *dev)
{
	struct ave_dev *ave = dev_get_drvdata(dev);

	v4l2_m2m_resume(ave->m2m);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ave_pm_ops, ave_suspend, ave_resume);

static const struct of_device_id ave_of_match[] = {
	{ .compatible = "apple,t8010-ave" },
	{ .compatible = "apple,t8015-ave" },
	{}
};
MODULE_DEVICE_TABLE(of, ave_of_match);

static struct platform_driver ave_driver = {
	.driver = {
		.name = "apple-ave",
		.of_match_table = ave_of_match,
		.pm = pm_sleep_ptr(&ave_pm_ops),
	},
	.probe = ave_probe,
	.remove = ave_remove,
};
module_platform_driver(ave_driver);

MODULE_DESCRIPTION("Apple T8010 video encoder (AVE2), V4L2 stateful H.264/HEVC");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_FIRMWARE("apple/ave-t8010.bin");
MODULE_FIRMWARE("apple/ave-t8015.bin");
