// SPDX-License-Identifier: GPL-2.0-only

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/esp32s31-radio.h>
#include <linux/ieee802154.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/skbuff.h>
#include <linux/timer.h>
#include <linux/unaligned.h>
#include <net/mac802154.h>

#define S31_WPAN_MIN_CHANNEL	11
#define S31_WPAN_MAX_CHANNEL	26
#define S31_WPAN_WAIT_MS	250

struct s31_wpan {
	struct ieee802154_hw *hw;
	struct mutex config_lock;
	spinlock_t event_lock;
	struct timer_list tx_timer;
	struct completion ed_ready;
	struct sk_buff *tx_held;
	struct ieee802154_hw_addr_filt filter;
	u8 channel;
	u32 tx_inflight;
	u32 tx_token;
	u32 tx_held_token;
	u32 tx_done_seq;
	u32 tx_wd_seq;
	u32 ed_token;
	s8 ed_value;
	bool tx_held_is_ack;
	bool promiscuous;
	bool started;
	bool suspended;
};

static void s31_wpan_report_tx(struct s31_wpan *wpan, struct sk_buff *skb,
			       int ret, u8 status)
{
	if (ret) {
		ieee802154_xmit_hw_error(wpan->hw, skb);
		return;
	}

	switch (status) {
	case S31_WPAN_TX_OK:
		ieee802154_xmit_complete(wpan->hw, skb, false);
		break;
	case S31_WPAN_TX_CHANNEL_BUSY:
		ieee802154_xmit_error(wpan->hw, skb, IEEE802154_CHANNEL_ACCESS_FAILURE);
		break;
	case S31_WPAN_TX_NO_ACK:
		ieee802154_xmit_error(wpan->hw, skb, IEEE802154_NO_ACK);
		break;
	default:
		ieee802154_xmit_hw_error(wpan->hw, skb);
		break;
	}
}

static void s31_wpan_tx_timeout(struct timer_list *t)
{
	struct s31_wpan *wpan = timer_container_of(wpan, t, tx_timer);
	unsigned long flags;
	struct sk_buff *skb = NULL;
	bool rearm = false, timed_out = false;

	spin_lock_irqsave(&wpan->event_lock, flags);
	if (wpan->tx_inflight) {
		if (wpan->tx_done_seq != wpan->tx_wd_seq) {
			wpan->tx_wd_seq = wpan->tx_done_seq;
			rearm = true;
		} else {
			wpan->tx_inflight = 0;
			skb = wpan->tx_held;
			wpan->tx_held = NULL;
			wpan->tx_held_is_ack = false;
			timed_out = true;
		}
	}
	spin_unlock_irqrestore(&wpan->event_lock, flags);
	if (rearm) {
		mod_timer(&wpan->tx_timer, jiffies + msecs_to_jiffies(S31_WPAN_WAIT_MS));
		return;
	}
	if (!timed_out)
		return;
	esp32s31_radio_wpan_tx_hw_timeout();
	if (skb)
		s31_wpan_report_tx(wpan, skb, -ETIMEDOUT, S31_WPAN_TX_FAILED);
}

static void s31_wpan_event(void *context, u8 type, const u8 *data, u16 length,
			    u8 status, s8 signal)
{
	struct s31_wpan *wpan = context;
	unsigned long flags;
	struct sk_buff *skb = NULL;
	u8 report_status = status;
	bool stop_timer = false;

	switch (type) {
	case S31_RADIO_IF_WPAN_RX:
		if (!length || length > S31_WPAN_MAX_PSDU - S31_WPAN_FCS_BYTES ||
		    !READ_ONCE(wpan->started))
			return;
		/* Deliver directly from radio event context (skips rx_work hop). */
		skb = dev_alloc_skb(length);
		if (skb) {
			skb_put_data(skb, data, length);
			ieee802154_rx_irqsafe(wpan->hw, skb, status);
		}
		break;
	case S31_RADIO_IF_WPAN_TX:
		if (length != sizeof(u32))
			return;
		spin_lock_irqsave(&wpan->event_lock, flags);
		wpan->tx_done_seq++;
		if (wpan->tx_inflight)
			wpan->tx_inflight--;
		if (wpan->tx_held) {
			if (!wpan->tx_held_is_ack) {
				skb = wpan->tx_held;
				wpan->tx_held = NULL;
				report_status = S31_WPAN_TX_OK;
			} else if (get_unaligned_le32(data) == wpan->tx_held_token) {
				skb = wpan->tx_held;
				wpan->tx_held = NULL;
				wpan->tx_held_is_ack = false;
			}
		}
		(void)stop_timer;
		spin_unlock_irqrestore(&wpan->event_lock, flags);
		if (skb)
			s31_wpan_report_tx(wpan, skb, 0, report_status);
		break;
	case S31_RADIO_IF_WPAN_ED:
		if (length == sizeof(u32) && get_unaligned_le32(data) == READ_ONCE(wpan->ed_token)) {
			WRITE_ONCE(wpan->ed_value, signal);
			complete(&wpan->ed_ready);
		}
		break;
	}
}

static const struct esp32s31_radio_wpan_ops s31_wpan_events = {
	.event = s31_wpan_event,
};

static int s31_wpan_xmit(struct ieee802154_hw *hw, struct sk_buff *skb)
{
	struct s31_wpan *wpan = hw->priv;
	unsigned long flags;
	bool ack_req, early_done, arm_timer;
	u32 token;
	int ret;

	if (!skb->len || skb->len > S31_WPAN_MAX_PSDU - S31_WPAN_FCS_BYTES)
		return -EMSGSIZE;

	ack_req = !!(skb->data[0] & IEEE802154_FC_ACK_REQ);
	spin_lock_irqsave(&wpan->event_lock, flags);
	if (!wpan->started) {
		spin_unlock_irqrestore(&wpan->event_lock, flags);
		return -ESHUTDOWN;
	}
	if (wpan->tx_held || wpan->tx_inflight >= S31_WPAN_TX_SLOTS - 1) {
		spin_unlock_irqrestore(&wpan->event_lock, flags);
		return -EBUSY;
	}
	token = ++wpan->tx_token;
	wpan->tx_inflight++;
	arm_timer = (wpan->tx_inflight == 1);
	if (arm_timer && !timer_pending(&wpan->tx_timer))
		wpan->tx_wd_seq = wpan->tx_done_seq;
	/* Early-complete non-ACK frames while ring space remains so mac802154
	 * keeps the next frame staged in SRAM ahead of TX_DONE IRQ. */
	early_done = !ack_req && wpan->tx_inflight < S31_WPAN_TX_SLOTS - 1;
	if (!early_done) {
		wpan->tx_held = skb;
		wpan->tx_held_token = token;
		wpan->tx_held_is_ack = ack_req;
	}
	spin_unlock_irqrestore(&wpan->event_lock, flags);

	ret = esp32s31_radio_wpan_tx_submit(skb, token);
	if (ret) {
		bool stop_timer;

		spin_lock_irqsave(&wpan->event_lock, flags);
		if (wpan->tx_inflight)
			wpan->tx_inflight--;
		if (wpan->tx_held == skb) {
			wpan->tx_held = NULL;
			wpan->tx_held_is_ack = false;
		}
		stop_timer = !wpan->tx_inflight;
		spin_unlock_irqrestore(&wpan->event_lock, flags);
		if (stop_timer)
			timer_delete(&wpan->tx_timer);
		return ret;
	}
	if (arm_timer && !timer_pending(&wpan->tx_timer))
		mod_timer(&wpan->tx_timer, jiffies + msecs_to_jiffies(S31_WPAN_WAIT_MS));
	if (early_done)
		ieee802154_xmit_complete(hw, skb, false);
	return 0;
}

static int s31_wpan_config(struct s31_wpan *wpan, u32 operation,
			    const struct ieee802154_hw_addr_filt *filter, bool promisc)
{
	struct s31_wifi_control request = {
		.operation = operation,
		.channel = wpan->channel,
		.field = le16_to_cpu(filter->pan_id),
		.offset = le16_to_cpu(filter->short_addr),
		.total = filter->pan_coord,
		.hidden = promisc,
	};

	memcpy(request.data, &filter->ieee_addr, sizeof(filter->ieee_addr));
	return esp32s31_radio_wpan_control(&request);
}

static int s31_wpan_start(struct ieee802154_hw *hw)
{
	struct s31_wpan *wpan = hw->priv;
	unsigned long flags;
	int ret;

	mutex_lock(&wpan->config_lock);
	ret = s31_wpan_config(wpan, S31_RADIO_WPAN_START, &wpan->filter, wpan->promiscuous);
	if (!ret) {
		spin_lock_irqsave(&wpan->event_lock, flags);
		wpan->started = true;
		spin_unlock_irqrestore(&wpan->event_lock, flags);
	}
	mutex_unlock(&wpan->config_lock);
	return ret;
}

static int s31_wpan_disable(struct ieee802154_hw *hw)
{
	struct s31_wpan *wpan = hw->priv;
	struct s31_wifi_control request = { .operation = S31_RADIO_WPAN_STOP };
	unsigned long flags;
	struct sk_buff *inflight;
	bool started;
	int ret;

	spin_lock_irqsave(&wpan->event_lock, flags);
	started = wpan->started;
	wpan->started = false;
	spin_unlock_irqrestore(&wpan->event_lock, flags);
	if (!started)
		return 0;

	unsigned long deadline = jiffies + msecs_to_jiffies(S31_WPAN_WAIT_MS);
	while (READ_ONCE(wpan->tx_inflight) && time_before(jiffies, deadline))
		usleep_range(1000, 2000);
	timer_delete_sync(&wpan->tx_timer);
	synchronize_rcu();
	spin_lock_irqsave(&wpan->event_lock, flags);
	inflight = wpan->tx_held;
	wpan->tx_held = NULL;
	wpan->tx_held_is_ack = false;
	wpan->tx_inflight = 0;
	spin_unlock_irqrestore(&wpan->event_lock, flags);
	esp32s31_radio_wpan_tx_hw_timeout();
	if (inflight)
		ieee802154_xmit_hw_error(hw, inflight);

	mutex_lock(&wpan->config_lock);
	ret = esp32s31_radio_wpan_control(&request);
	mutex_unlock(&wpan->config_lock);
	return ret;
}

static void s31_wpan_stop(struct ieee802154_hw *hw)
{
	int ret = s31_wpan_disable(hw);

	if (ret)
		dev_err(hw->parent, "failed to stop WPAN radio (%d)\n", ret);
}

static int s31_wpan_ed(struct ieee802154_hw *hw, u8 *level)
{
	struct s31_wpan *wpan = hw->priv;
	struct s31_wifi_control request = { .operation = S31_RADIO_WPAN_ED };
	int ret;

	mutex_lock(&wpan->config_lock);
	if (!READ_ONCE(wpan->started)) {
		ret = -ENETDOWN;
		goto out;
	}
	reinit_completion(&wpan->ed_ready);
	request.total = wpan->ed_token + 1;
	WRITE_ONCE(wpan->ed_token, request.total);
	ret = esp32s31_radio_wpan_control(&request);
	if (!ret && !wait_for_completion_timeout(&wpan->ed_ready,
						  msecs_to_jiffies(S31_WPAN_WAIT_MS)))
		ret = -ETIMEDOUT;
	if (!ret)
		*level = clamp_t(int, (READ_ONCE(wpan->ed_value) + 100) * 255 / 80, 0, 255);
out:
	mutex_unlock(&wpan->config_lock);
	return ret;
}

static int s31_wpan_set_channel(struct ieee802154_hw *hw, u8 page, u8 channel)
{
	struct s31_wpan *wpan = hw->priv;
	struct s31_wifi_control request = {
		.operation = S31_RADIO_WPAN_CHANNEL,
		.channel = channel,
	};
	int ret = 0;

	if (page || channel < S31_WPAN_MIN_CHANNEL || channel > S31_WPAN_MAX_CHANNEL)
		return -EINVAL;
	mutex_lock(&wpan->config_lock);
	if (READ_ONCE(wpan->started))
		ret = esp32s31_radio_wpan_control(&request);
	if (!ret)
		wpan->channel = channel;
	mutex_unlock(&wpan->config_lock);
	return ret;
}

static int s31_wpan_set_filter(struct ieee802154_hw *hw,
			      struct ieee802154_hw_addr_filt *filter,
			      unsigned long changed)
{
	struct s31_wpan *wpan = hw->priv;
	struct ieee802154_hw_addr_filt next;
	int ret = 0;

	mutex_lock(&wpan->config_lock);
	next = wpan->filter;
	if (changed & IEEE802154_AFILT_PANID_CHANGED)
		next.pan_id = filter->pan_id;
	if (changed & IEEE802154_AFILT_SADDR_CHANGED)
		next.short_addr = filter->short_addr;
	if (changed & IEEE802154_AFILT_IEEEADDR_CHANGED)
		next.ieee_addr = filter->ieee_addr;
	if (changed & IEEE802154_AFILT_PANC_CHANGED)
		next.pan_coord = filter->pan_coord;

	if (READ_ONCE(wpan->started))
		ret = s31_wpan_config(wpan, S31_RADIO_WPAN_FILTER, &next, wpan->promiscuous);
	if (!ret)
		wpan->filter = next;
	mutex_unlock(&wpan->config_lock);
	return ret;
}

static int s31_wpan_set_promisc(struct ieee802154_hw *hw, bool enable)
{
	struct s31_wpan *wpan = hw->priv;
	int ret = 0;

	mutex_lock(&wpan->config_lock);
	if (READ_ONCE(wpan->started))
		ret = s31_wpan_config(wpan, S31_RADIO_WPAN_FILTER, &wpan->filter, enable);
	if (!ret)
		wpan->promiscuous = enable;
	mutex_unlock(&wpan->config_lock);
	return ret;
}

static const struct ieee802154_ops s31_wpan_ops = {
	.owner = THIS_MODULE,
	.start = s31_wpan_start,
	.stop = s31_wpan_stop,
	.xmit_async = s31_wpan_xmit,
	.ed = s31_wpan_ed,
	.set_channel = s31_wpan_set_channel,
	.set_hw_addr_filt = s31_wpan_set_filter,
	.set_promiscuous_mode = s31_wpan_set_promisc,
};

static void s31_wpan_release_role(void *unused)
{
	esp32s31_radio_role_put(ESP32S31_RADIO_WPAN);
}

static int s31_wpan_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s31_wifi_control request = { .operation = S31_RADIO_WPAN_CAP };
	struct ieee802154_hw *hw;
	struct s31_wpan *wpan;
	int ret;

	ret = esp32s31_radio_link_consumer(dev);
	if (ret)
		return ret;

	ret = esp32s31_radio_role_get_dev(ESP32S31_RADIO_WPAN, dev);
	if (ret)
		return dev_err_probe(dev, ret, "WPAN XIP role unavailable\n");
	ret = devm_add_action_or_reset(dev, s31_wpan_release_role, NULL);
	if (ret)
		return ret;

	ret = esp32s31_radio_wpan_control(&request);
	if (ret)
		return dev_err_probe(dev, ret == -ENODEV ? -EPROBE_DEFER : ret,
				     "IEEE 802.15.4 service unavailable\n");
	if (request.field != S31_RADIO_WPAN_ABI)
		return -EPROTONOSUPPORT;

	hw = ieee802154_alloc_hw(sizeof(*wpan), &s31_wpan_ops);
	if (!hw)
		return -ENOMEM;
	wpan = hw->priv;
	wpan->hw = hw;
	mutex_init(&wpan->config_lock);
	spin_lock_init(&wpan->event_lock);
	timer_setup(&wpan->tx_timer, s31_wpan_tx_timeout, 0);
	init_completion(&wpan->ed_ready);

	hw->parent = dev;
	hw->flags = IEEE802154_HW_OMIT_CKSUM | IEEE802154_HW_AFILT | IEEE802154_HW_PROMISCUOUS;
	hw->phy->supported.channels[0] = GENMASK(S31_WPAN_MAX_CHANNEL, S31_WPAN_MIN_CHANNEL);
	hw->phy->current_page = 0;
	hw->phy->current_channel = S31_WPAN_MIN_CHANNEL;
	wpan->channel = hw->phy->current_channel;
	ieee802154_random_extended_addr(&hw->phy->perm_extended_addr);
	wpan->filter.ieee_addr = hw->phy->perm_extended_addr;
	wpan->filter.pan_id = cpu_to_le16(IEEE802154_PAN_ID_BROADCAST);
	wpan->filter.short_addr = cpu_to_le16(IEEE802154_ADDR_SHORT_BROADCAST);

	ret = esp32s31_radio_wpan_register(&s31_wpan_events, wpan);
	if (ret)
		goto free_hw;
	ret = ieee802154_register_hw(hw);
	if (ret)
		goto unregister;
	platform_set_drvdata(pdev, hw);
	return 0;

unregister:
	esp32s31_radio_wpan_unregister(&s31_wpan_events);
free_hw:
	ieee802154_free_hw(hw);
	return ret;
}

static void s31_wpan_remove(struct platform_device *pdev)
{
	struct ieee802154_hw *hw = platform_get_drvdata(pdev);

	ieee802154_unregister_hw(hw);
	esp32s31_radio_wpan_unregister(&s31_wpan_events);
	ieee802154_free_hw(hw);
}

static int s31_wpan_suspend(struct device *dev)
{
	struct ieee802154_hw *hw = dev_get_drvdata(dev);
	struct s31_wpan *wpan = hw->priv;

	wpan->suspended = READ_ONCE(wpan->started);
	return s31_wpan_disable(hw);
}

static int s31_wpan_resume(struct device *dev)
{
	struct ieee802154_hw *hw = dev_get_drvdata(dev);
	struct s31_wpan *wpan = hw->priv;

	return wpan->suspended ? s31_wpan_start(hw) : 0;
}

static void s31_wpan_shutdown(struct platform_device *pdev)
{
	s31_wpan_suspend(&pdev->dev);
}

static DEFINE_SIMPLE_DEV_PM_OPS(s31_wpan_pm, s31_wpan_suspend, s31_wpan_resume);

static const struct of_device_id s31_wpan_of[] = {
	{ .compatible = "espressif,esp32s31-wpan" },
	{ }
};
MODULE_DEVICE_TABLE(of, s31_wpan_of);

static struct platform_driver s31_wpan_driver = {
	.probe = s31_wpan_probe,
	.remove = s31_wpan_remove,
	.shutdown = s31_wpan_shutdown,
	.driver = {
		.name = "esp32s31-wpan",
		.of_match_table = s31_wpan_of,
		.pm = pm_sleep_ptr(&s31_wpan_pm),
	},
};
module_platform_driver(s31_wpan_driver);

MODULE_DESCRIPTION("Espressif ESP32-S31 IEEE 802.15.4 radio");
MODULE_LICENSE("GPL");
