// SPDX-License-Identifier: GPL-2.0-only
/* Shared load boundary for the ESP32-S31 radio runtime and IDF payload. */

#include <linux/atomic.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/esp32s31-radio.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pm.h>
#include <linux/platform_device.h>
#include <linux/stringify.h>

#include "esp32s31-radio-internal.h"

const char s31_radio_modinfo_anchor[] __used __section(".modinfo") =
	"esp32s31_radio_core_abi=" __stringify(ESP32S31_RADIO_CORE_ABI_VERSION);

static bool s31_radio_started;
static bool s31_radio_suspended;
static bool s31_radio_hmac_registered;
static DEFINE_MUTEX(s31_radio_lifetime_lock);
static unsigned long s31_radio_active_roles;
static struct device *s31_radio_device;
static bool s31_radio_removing;
static u32 s31_radio_configured_features;
static u32 s31_radio_generation;
static DEFINE_SPINLOCK(s31_aes_coex_lock);
static DECLARE_WAIT_QUEUE_HEAD(s31_aes_idle_wq);
static bool s31_radio_wifi_assoc;
static unsigned int s31_aes_inflight;

void esp32s31_radio_set_wifi_associated(bool associated)
{
	unsigned long flags;

	spin_lock_irqsave(&s31_aes_coex_lock, flags);
	s31_radio_wifi_assoc = associated;
	spin_unlock_irqrestore(&s31_aes_coex_lock, flags);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_set_wifi_associated);

void esp32s31_radio_wait_aes_idle(void)
{
	wait_event(s31_aes_idle_wq, ({
		unsigned long flags;
		bool idle;

		spin_lock_irqsave(&s31_aes_coex_lock, flags);
		idle = s31_aes_inflight == 0;
		spin_unlock_irqrestore(&s31_aes_coex_lock, flags);
		idle;
	}));
}
EXPORT_SYMBOL_GPL(esp32s31_radio_wait_aes_idle);

bool esp32s31_radio_wifi_associated(void)
{
	unsigned long flags;
	bool assoc;

	spin_lock_irqsave(&s31_aes_coex_lock, flags);
	assoc = s31_radio_wifi_assoc;
	spin_unlock_irqrestore(&s31_aes_coex_lock, flags);
	return assoc;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_wifi_associated);

bool esp32s31_radio_aes_try_get(void)
{
	unsigned long flags;
	bool acquired = false;

	spin_lock_irqsave(&s31_aes_coex_lock, flags);
	if (!s31_radio_wifi_assoc) {
		s31_aes_inflight++;
		acquired = true;
	}
	spin_unlock_irqrestore(&s31_aes_coex_lock, flags);
	return acquired;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_aes_try_get);

void esp32s31_radio_aes_put(void)
{
	unsigned long flags;
	bool wake = false;

	spin_lock_irqsave(&s31_aes_coex_lock, flags);
	if (WARN_ON(!s31_aes_inflight)) {
		spin_unlock_irqrestore(&s31_aes_coex_lock, flags);
		return;
	}
	if (--s31_aes_inflight == 0)
		wake = true;
	spin_unlock_irqrestore(&s31_aes_coex_lock, flags);
	if (wake)
		wake_up_all(&s31_aes_idle_wq);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_aes_put);

u32 esp32s31_radio_get_generation(void)
{
	return READ_ONCE(s31_radio_generation);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_get_generation);
static char *s31_radio_mode = "combo";
static bool s31_radio_direct_hci = false;
module_param_named(mode, s31_radio_mode, charp, 0400);
MODULE_PARM_DESC(mode, "radio profile: wifi, bt, wpan, or combo");
module_param_named(direct_hci, s31_radio_direct_hci, bool, 0400);
MODULE_PARM_DESC(direct_hci, "expose /dev/s31-hci instead of Linux hci0");

static int s31_radio_parse_mode(bool *enable_wifi, bool *enable_bt)
{
	if (!strcmp(s31_radio_mode, "wifi")) {
		*enable_wifi = true;
		*enable_bt = false;
	} else if (!strcmp(s31_radio_mode, "bt")) {
		*enable_wifi = false;
		*enable_bt = true;
	} else if (!strcmp(s31_radio_mode, "wpan")) {
		*enable_wifi = false;
		*enable_bt = false;
	} else if (!strcmp(s31_radio_mode, "combo")) {
		*enable_wifi = true;
		*enable_bt = true;
	} else {
		return -EINVAL;
	}
	return 0;
}

static void s31_radio_enable_hmac(struct device *dev)
{
	int ret;

	if (!s31_radio_fw_sha256_enable() || s31_radio_hmac_registered)
		return;
	ret = s31_radio_hmac_register();
	if (ret) {
		s31_radio_fw_sha256_disable();
		dev_warn(dev, "can't register hardware HMAC: %d\n", ret);
	} else {
		s31_radio_hmac_registered = true;
	}
}

static int s31_radio_start_locked(struct device *dev)
{
	bool wifi = s31_radio_configured_features & S31_RADIO_FEATURE_WIFI;
	bool bt = s31_radio_configured_features & S31_RADIO_FEATURE_BLUETOOTH;
	int ret;

	ret = s31_radio_fw_reset();
	if (ret)
		return ret;

	/* Establish the power lease before publishing the init task: its
	 * post-IDF reclaim uses the same PMU lock. */
	s31_linux_pmu_radio_vote(true);
	ret = s31_radio_runtime_init(wifi, bt);
	if (ret)
		goto release_power;
	s31_radio_started = true;
	ret = s31_radio_runtime_wait_ready();
	if (ret) {
		s31_radio_runtime_shutdown();
		s31_radio_started = false;
		goto release_power;
	}
	WRITE_ONCE(s31_radio_generation, s31_radio_generation + 1);
	s31_radio_enable_hmac(dev);
	dev_info(dev, "radio core ABI %u mode=%s direct_hci=%u ready\n",
		 ESP32S31_RADIO_CORE_ABI_VERSION, s31_radio_mode, s31_radio_direct_hci);
	return 0;

release_power:
	s31_linux_pmu_radio_vote(false);
	return ret;
}

static int s31_radio_stop_locked(void)
{
	int ret;

	if (!s31_radio_started)
		return 0;
	if (s31_radio_hmac_registered)
		s31_radio_fw_sha256_disable();
	ret = s31_radio_runtime_shutdown();
	s31_radio_started = false;
	s31_linux_pmu_radio_vote(false);
	return ret;
}

int esp32s31_radio_link_consumer(struct device *dev)
{
	struct device_node *node __free(device_node) =
		of_parse_phandle(dev->of_node, "espressif,radio", 0);
	struct platform_device *radio;
	struct device_link *link;

	if (!node)
		return -EINVAL;
	radio = of_find_device_by_node(node);
	if (!radio)
		return -EPROBE_DEFER;
	link = device_link_add(dev, &radio->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	put_device(&radio->dev);
	return link ? 0 : -EINVAL;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_link_consumer);

int esp32s31_radio_role_get_dev(enum esp32s31_radio_role role, struct device *dev)
{
	unsigned long needed = 0, active;
	int ret;

	if (role <= ESP32S31_RADIO_COMMON || role >= ESP32S31_RADIO_ROLES)
		return -EINVAL;
	mutex_lock(&s31_radio_lifetime_lock);
	if (!s31_radio_device || s31_radio_removing || s31_radio_suspended) {
		ret = -EPROBE_DEFER;
		goto out;
	}
	if (s31_radio_configured_features & S31_RADIO_FEATURE_WIFI)
		needed |= BIT(ESP32S31_RADIO_WIFI);
	if (s31_radio_configured_features & S31_RADIO_FEATURE_BLUETOOTH)
		needed |= BIT(ESP32S31_RADIO_BT);
	if (role != ESP32S31_RADIO_WPAN && !(needed & BIT(role))) {
		ret = -ENODEV;
		goto out;
	}
	if (s31_radio_active_roles & BIT(role)) {
		ret = -EBUSY;
		goto out;
	}

	active = s31_radio_active_roles | BIT(role);
	if (role == ESP32S31_RADIO_WPAN && !s31_radio_started &&
	    (active & needed) != needed) {
		ret = -EPROBE_DEFER;
		goto out;
	}

	if (dev && dev->of_node) {
		ret = s31_radio_fw_register_extent(role, dev->of_node);
		if (ret)
			goto out;
	}
	ret = s31_radio_fw_attach(role);
	if (ret)
		goto out;
	if (!s31_radio_started && (active & needed) == needed) {
		ret = s31_radio_start_locked(s31_radio_device);
		if (ret)
			goto out;
	}
	s31_radio_active_roles = active;

out:
	mutex_unlock(&s31_radio_lifetime_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_role_get_dev);

int esp32s31_radio_role_get(enum esp32s31_radio_role role)
{
	return esp32s31_radio_role_get_dev(role, NULL);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_role_get);

void esp32s31_radio_role_put(enum esp32s31_radio_role role)
{
	mutex_lock(&s31_radio_lifetime_lock);
	if (WARN_ON_ONCE(role <= ESP32S31_RADIO_COMMON ||
			 role >= ESP32S31_RADIO_ROLES ||
			 !(s31_radio_active_roles & BIT(role))))
		goto out;
	s31_radio_active_roles &= ~BIT(role);
	/* The closed controllers still own callback addresses until their
	 * shared runtime has joined the owners. Do not hot-unmap a role while
	 * a sibling is active. The platform remove path retires all mappings. */
	if (!s31_radio_active_roles && s31_radio_stop_locked())
		dev_warn(s31_radio_device, "radio shutdown reported an error\n");

out:
	mutex_unlock(&s31_radio_lifetime_lock);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_role_put);

static bool s31_radio_child_enabled(struct device_node *parent, const char *compatible,
				    enum esp32s31_radio_role role)
{
	struct device_node *child = of_get_compatible_child(parent, compatible);
	bool enabled = false;

	if (!child)
		return false;
	if (of_device_is_available(child) &&
	    (of_property_present(child, "espressif,xip-extent") || s31_radio_fw_present(role)))
		enabled = true;
	of_node_put(child);
	return enabled;
}

static int esp32s31_radio_probe(struct platform_device *pdev)
{
	bool enable_bt, enable_wifi;
	int ret;

	ret = s31_radio_parse_mode(&enable_wifi, &enable_bt);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "invalid radio mode=%s\n", s31_radio_mode);

	mutex_lock(&s31_radio_lifetime_lock);
	if (s31_radio_device) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = s31_radio_fw_load(&pdev->dev);
	if (ret)
		goto unlock;

	if (enable_wifi && !s31_radio_child_enabled(pdev->dev.of_node, "espressif,esp32s31-wifi",
						    ESP32S31_RADIO_WIFI))
		enable_wifi = false;
	if (enable_bt && !s31_radio_child_enabled(pdev->dev.of_node, "espressif,esp32s31-btdm",
						  ESP32S31_RADIO_BT))
		enable_bt = false;

	if ((enable_wifi && !IS_ENABLED(CONFIG_ESP32S31_WIFI)) ||
	    (enable_bt && !IS_ENABLED(CONFIG_BT_ESP32S31))) {
		s31_radio_fw_unload();
		ret = dev_err_probe(&pdev->dev, -ENODEV, "radio profile has no built frontend\n");
		goto unlock;
	}

	s31_radio_configured_features =
		(enable_wifi ? S31_RADIO_FEATURE_WIFI : 0) |
		(enable_bt ? S31_RADIO_FEATURE_BLUETOOTH : 0);
	s31_radio_device = &pdev->dev;
	s31_radio_removing = false;
	mutex_unlock(&s31_radio_lifetime_lock);

	ret = of_platform_populate(pdev->dev.of_node, NULL, NULL, &pdev->dev);
	if (ret)
		goto unload;
	return 0;

unload:
	mutex_lock(&s31_radio_lifetime_lock);
	s31_radio_stop_locked();
	s31_radio_device = NULL;
	s31_radio_configured_features = 0;
	s31_radio_fw_unload();
unlock:
	mutex_unlock(&s31_radio_lifetime_lock);
	return ret;
}

static void esp32s31_radio_remove(struct platform_device *pdev)
{
	mutex_lock(&s31_radio_lifetime_lock);
	s31_radio_removing = true;
	mutex_unlock(&s31_radio_lifetime_lock);
	/* Retire DT children and WPAN's supplier link while the runtime is live. */
	of_platform_depopulate(&pdev->dev);

	mutex_lock(&s31_radio_lifetime_lock);
	if (s31_radio_stop_locked())
		dev_warn(&pdev->dev, "radio shutdown reported an error\n");
	s31_radio_fw_unload();
	s31_radio_started = false;
	s31_radio_suspended = false;
	s31_radio_configured_features = 0;
	s31_radio_active_roles = 0;
	s31_radio_device = NULL;
	mutex_unlock(&s31_radio_lifetime_lock);
}

static int esp32s31_radio_resume(struct device *dev)
{
	int ret = 0;

	mutex_lock(&s31_radio_lifetime_lock);
	if (s31_radio_suspended) {
		if (s31_radio_active_roles)
			ret = s31_radio_start_locked(dev);
		if (!ret)
			s31_radio_suspended = false;
	}
	mutex_unlock(&s31_radio_lifetime_lock);
	if (ret)
		dev_err(dev, "radio resume failed; interfaces remain detached: %d\n", ret);
	return ret;
}

static int esp32s31_radio_suspend(struct device *dev)
{
	int ret, recover;

	mutex_lock(&s31_radio_lifetime_lock);
	/* The frontend children and WPAN device link quiesce before the core. */
	ret = s31_radio_stop_locked();
	s31_radio_suspended = true;
	if (ret && s31_radio_active_roles) {
		recover = s31_radio_start_locked(dev);
		if (recover)
			dev_err(dev, "radio rollback also failed: %d\n", recover);
		else
			s31_radio_suspended = false;
	}
	mutex_unlock(&s31_radio_lifetime_lock);
	return ret;
}

static void esp32s31_radio_shutdown(struct platform_device *pdev)
{
	mutex_lock(&s31_radio_lifetime_lock);
	s31_radio_stop_locked();
	mutex_unlock(&s31_radio_lifetime_lock);
}

static DEFINE_SIMPLE_DEV_PM_OPS(esp32s31_radio_pm_ops,
					esp32s31_radio_suspend, esp32s31_radio_resume);

static const struct of_device_id esp32s31_radio_of_match[] = {
	{ .compatible = "espressif,esp32s31-radio" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32s31_radio_of_match);

static struct platform_driver esp32s31_radio_driver = {
	.probe = esp32s31_radio_probe,
	.remove = esp32s31_radio_remove,
	.shutdown = esp32s31_radio_shutdown,
	.driver = {
		.name = "esp32s31-radio",
		.of_match_table = esp32s31_radio_of_match,
		.pm = pm_sleep_ptr(&esp32s31_radio_pm_ops),
	},
};
static int __init esp32s31_radio_init(void)
{
	return platform_driver_register(&esp32s31_radio_driver);
}
module_init(esp32s31_radio_init);

static void __exit esp32s31_radio_exit(void)
{
	platform_driver_unregister(&esp32s31_radio_driver);
	if (s31_radio_hmac_registered)
		s31_radio_hmac_unregister();
}
module_exit(esp32s31_radio_exit);

MODULE_DESCRIPTION("ESP32-S31 shared firmware, PHY and radio runtime");
MODULE_AUTHOR("S31 Linux contributors");
MODULE_LICENSE("GPL v2");
MODULE_VERSION("4");
