// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple AOP "aop-button" service: the iPhone 7's haptics
 *
 * The Always-On Processor's button service owns the haptics of the iPhone
 * 7's solid Home button. The AOP talks to the Maggie FPGA for them, over a
 * line of its own, and it does so for every start of the Taptic Engine's
 * amplifier as well: until the service was told that Maggie is up, that
 * amplifier never finishes its start ("still busy").
 *
 *   0x20  a vote for the line to Maggie (slot, u32 1 or 0)
 *   0x21  a vote for its clock (the same)
 *   0x26  Maggie is ready (slot, u8 1)
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aop.h>
#include <linux/soc/apple/aop-haptics.h>
#include <linux/unaligned.h>

#define AOP_HAPTICS_VOTE_LINE	0x20
#define AOP_HAPTICS_VOTE_CLOCK	0x21
#define AOP_HAPTICS_READY	0x26

struct apple_aop_haptics {
	struct device *dev;
	struct apple_aop_service service;
	struct mutex lock;		/* the state below */
	bool ready, line, clock;
};

static int aop_haptics_call(struct apple_aop_haptics *haptics, u16 cmd, const void *req, size_t len)
{
	u32 status = 0;
	int ret;

	ret = apple_aop_call_status(&haptics->service, cmd, req, len, NULL, 0, &status);
	if (!ret && status)
		ret = -EIO;
	if (ret)
		dev_err(haptics->dev, "command %#x: %d (status %#x)\n", cmd, ret, status);
	return ret;
}

static int aop_haptics_vote(struct apple_aop_haptics *haptics, u16 cmd, bool on, bool *voted)
{
	__le32 req[2] = { 0, cpu_to_le32(on) };
	int ret;

	if (*voted == on)
		return 0;
	ret = aop_haptics_call(haptics, cmd, req, sizeof(req));
	if (!ret)
		*voted = on;
	return ret;
}

static void aop_haptics_unvote(struct apple_aop_haptics *haptics)
{
	aop_haptics_vote(haptics, AOP_HAPTICS_VOTE_CLOCK, false, &haptics->clock);
	aop_haptics_vote(haptics, AOP_HAPTICS_VOTE_LINE, false, &haptics->line);
}

int apple_aop_haptics_set(struct apple_aop_haptics *haptics, bool on)
{
	static const u8 ready[5] = { [4] = 1 };
	int ret;

	guard(mutex)(&haptics->lock);
	if (!on) {
		aop_haptics_unvote(haptics);
		return 0;
	}
	/* once: it starts the firmware's side of Maggie, which then stays */
	if (!haptics->ready) {
		ret = aop_haptics_call(haptics, AOP_HAPTICS_READY, ready, sizeof(ready));
		if (ret)
			return ret;
		haptics->ready = true;
	}
	ret = aop_haptics_vote(haptics, AOP_HAPTICS_VOTE_LINE, true, &haptics->line);
	if (!ret) {
		usleep_range(5000, 6000);
		ret = aop_haptics_vote(haptics, AOP_HAPTICS_VOTE_CLOCK, true, &haptics->clock);
	}
	if (ret)
		aop_haptics_unvote(haptics);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_aop_haptics_set);

static void aop_haptics_put(void *data)
{
	put_device(data);
}

struct apple_aop_haptics *devm_apple_aop_haptics_get(struct device *dev)
{
	struct apple_aop_haptics *haptics;
	struct platform_device *pdev;
	struct device_node *np;
	int ret;

	np = of_parse_phandle(dev->of_node, "apple,aop-button", 0);
	if (!np)
		return NULL;
	/* The AOP registers the device once its firmware announced the service. */
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	ret = devm_add_action_or_reset(dev, aop_haptics_put, &pdev->dev);
	if (ret)
		return ERR_PTR(ret);

	haptics = platform_get_drvdata(pdev);
	if (!haptics)
		return ERR_PTR(-EPROBE_DEFER);
	/* Unbind the consumer before the service goes away. */
	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return ERR_PTR(-EINVAL);
	return haptics;
}
EXPORT_SYMBOL_GPL(devm_apple_aop_haptics_get);

static int aop_haptics_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	struct apple_aop_haptics *haptics;

	if (!service)
		return -ENODEV;
	haptics = devm_kzalloc(&pdev->dev, sizeof(*haptics), GFP_KERNEL);
	if (!haptics)
		return -ENOMEM;
	haptics->dev = &pdev->dev;
	haptics->service = *service;
	mutex_init(&haptics->lock);
	platform_set_drvdata(pdev, haptics);
	return 0;
}

static const struct of_device_id aop_haptics_of_match[] = {
	{ .compatible = "apple,t8010-aop-button" },
	{}
};
MODULE_DEVICE_TABLE(of, aop_haptics_of_match);

static struct platform_driver aop_haptics_driver = {
	.driver = {
		.name = "apple-aop-haptics",
		.of_match_table = aop_haptics_of_match,
		/* "ready" goes to the firmware once per boot */
		.suppress_bind_attrs = true,
	},
	.probe = aop_haptics_probe,
};
module_platform_driver(aop_haptics_driver);

MODULE_DESCRIPTION("Apple AOP button service (iPhone 7 haptics)");
MODULE_LICENSE("Dual MIT/GPL");
