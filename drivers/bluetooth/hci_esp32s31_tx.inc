/* SPDX-License-Identifier: GPL-2.0-only */
/* hdev->send transfers ownership on success. EAGAIN cannot be returned for
 * transient ring pressure: hci_send_frame frees that skb instead of retrying.
 * Keep a bounded native FIFO in Linux memory, then copy to the SRAM ring.
 * The existing radio owner retries after a real slot-release edge, on its
 * Linux stack after leaving the foreign window. No additional worker/poll.
 */
#define S31_NATIVE_TX_MAX_PENDING 64U
#define S31_NATIVE_TX_DRAIN_BUDGET 16U
static unsigned long s31_native_tx_accepted, s31_native_tx_forwarded;
static unsigned long s31_native_tx_deferred, s31_native_tx_cancelled;
static unsigned long s31_native_tx_failed, s31_native_tx_peak, s31_native_tx_pending;
module_param_named(bt_native_tx_accepted, s31_native_tx_accepted, ulong, 0400);
module_param_named(bt_native_tx_forwarded, s31_native_tx_forwarded, ulong, 0400);
module_param_named(bt_native_tx_deferred, s31_native_tx_deferred, ulong, 0400);
module_param_named(bt_native_tx_cancelled, s31_native_tx_cancelled, ulong, 0400);
module_param_named(bt_native_tx_failed, s31_native_tx_failed, ulong, 0400);
module_param_named(bt_native_tx_peak, s31_native_tx_peak, ulong, 0400);
module_param_named(bt_native_tx_pending, s31_native_tx_pending, ulong, 0400);

static unsigned int s31_hci_native_tx_limit(struct hci_dev *hdev)
{
    /* Normal HCI producers already obey these credits. One additional slot
     * admits the serialized command. Cap raw-socket injection independently;
     * it must not turn controller backpressure into unbounded kernel memory.
     */
    unsigned int limit = 1;
    limit += min_t(unsigned int, READ_ONCE(hdev->acl_pkts), S31_NATIVE_TX_MAX_PENDING);
    limit += min_t(unsigned int, READ_ONCE(hdev->le_pkts), S31_NATIVE_TX_MAX_PENDING);
    limit += min_t(unsigned int, READ_ONCE(hdev->sco_pkts), S31_NATIVE_TX_MAX_PENDING);
    limit += min_t(unsigned int, READ_ONCE(hdev->iso_pkts), S31_NATIVE_TX_MAX_PENDING);
    return min_t(unsigned int, limit, S31_NATIVE_TX_MAX_PENDING);
}

static inline void s31_hci_native_tx_account_ok(struct hci_dev *hdev, u8 type, unsigned int len)
{
    switch (type) {
    case HCI_COMMAND_PKT: hdev->stat.cmd_tx++; break;
    case HCI_ACLDATA_PKT: hdev->stat.acl_tx++; break;
    case HCI_SCODATA_PKT: hdev->stat.sco_tx++; break;
    }
    hdev->stat.byte_tx += len;
    s31_native_tx_forwarded++;
}

/* tx_queue.lock serializes admission, retries and close/flush. Retire skbs and
 * kick the radio dispatcher after dropping tx_queue.lock so kfree_skb and
 * dispatcher wakeups never execute with IRQs disabled under tx_queue.lock.
 */
static bool s31_hci_native_tx_drain_locked(struct s31_hci *radio,
                                           struct sk_buff_head *free_q)
{
    unsigned int budget = S31_NATIVE_TX_DRAIN_BUDGET;
    struct sk_buff *skb;
    bool sent = false;

    while (budget-- && (skb = skb_peek(&radio->tx_queue))) {
        u8 type = hci_skb_pkt_type(skb);
        int ret = esp32s31_radio_hci_send_nowake(type, skb->data, skb->len);
        if (ret == -EAGAIN) {
            s31_native_tx_deferred++;
            break; /* Preserve this skb and all suffixes in FIFO order. */
        }
        __skb_unlink(skb, &radio->tx_queue);
        s31_native_tx_pending--;
        if (ret) {
            s31_native_tx_failed++;
            radio->hdev->stat.err_tx++;
        } else {
            s31_hci_native_tx_account_ok(radio->hdev, type, skb->len);
            sent = true;
        }
        __skb_queue_tail(free_q, skb);
    }
    return sent;
}

static void s31_hci_native_tx_ready(void *context)
{
    struct s31_hci *radio = context;
    struct sk_buff_head free_q;
    unsigned long flags;
    bool sent = false;

    if (skb_queue_empty_lockless(&radio->tx_queue))
        return;

    __skb_queue_head_init(&free_q);
    spin_lock_irqsave(&radio->tx_queue.lock, flags);
    if (!radio->tx_stopped && !READ_ONCE(radio->suspended))
        sent = s31_hci_native_tx_drain_locked(radio, &free_q);
    spin_unlock_irqrestore(&radio->tx_queue.lock, flags);

    if (sent)
        esp32s31_radio_hci_tx_kick();
    __skb_queue_purge(&free_q);
}

static void s31_hci_native_tx_purge(struct s31_hci *radio, bool stop)
{
    struct sk_buff_head free_q;
    struct sk_buff *skb;
    unsigned long flags;

    __skb_queue_head_init(&free_q);
    spin_lock_irqsave(&radio->tx_queue.lock, flags);
    if (stop)
        radio->tx_stopped = true;
    while ((skb = __skb_dequeue(&radio->tx_queue))) {
        s31_native_tx_pending--;
        s31_native_tx_cancelled++;
        __skb_queue_tail(&free_q, skb);
    }
    spin_unlock_irqrestore(&radio->tx_queue.lock, flags);
    __skb_queue_purge(&free_q);
}

static void s31_hci_native_tx_start(struct s31_hci *radio)
{
    unsigned long flags;
    spin_lock_irqsave(&radio->tx_queue.lock, flags);
    radio->tx_stopped = false;
    spin_unlock_irqrestore(&radio->tx_queue.lock, flags);
}

static int s31_hci_native_tx_submit(struct hci_dev *hdev, struct sk_buff *skb)
{
    struct s31_hci *radio = hci_get_drvdata(hdev);
    struct sk_buff_head free_q;
    u8 type;
    unsigned long flags;
    bool sent = false;
    bool free_direct = false;
    int ret = 0;

    if (!skb || skb->len > ESP32S31_RADIO_HCI_FRAME_MAX - 1)
        return -EMSGSIZE;
    type = hci_skb_pkt_type(skb);
    if (!s31_hci_frame_valid(type, skb->data, skb->len))
        return -EINVAL;

    __skb_queue_head_init(&free_q);
    spin_lock_irqsave(&radio->tx_queue.lock, flags);
    if (radio->tx_stopped || READ_ONCE(radio->suspended)) {
        ret = -ENODEV;
        goto out;
    }
    /* Fast path: when FIFO is empty, enqueue directly into SRAM TX ring
     * without tx_queue list churn or duplicate validation. */
    if (likely(skb_queue_empty(&radio->tx_queue))) {
        int qret = esp32s31_radio_hci_send_nowake(type, skb->data, skb->len);
        if (likely(qret == 0)) {
            s31_native_tx_accepted++;
            s31_hci_native_tx_account_ok(hdev, type, skb->len);
            sent = true;
            free_direct = true;
            goto out;
        }
        if (qret != -EAGAIN) {
            s31_native_tx_accepted++;
            s31_native_tx_failed++;
            hdev->stat.err_tx++;
            free_direct = true;
            goto out;
        }
        s31_native_tx_deferred++;
    } else if (skb_queue_len(&radio->tx_queue) >= s31_hci_native_tx_limit(hdev)) {
        ret = -ENOBUFS; /* Rejected: caller still owns this skb. */
        goto out;
    }
    __skb_queue_tail(&radio->tx_queue, skb);
    s31_native_tx_accepted++;
    s31_native_tx_pending++;
    s31_native_tx_peak = max(s31_native_tx_peak, s31_native_tx_pending);
    if (skb_queue_len(&radio->tx_queue) > 1)
        sent = s31_hci_native_tx_drain_locked(radio, &free_q);
out:
    spin_unlock_irqrestore(&radio->tx_queue.lock, flags);
    if (sent)
        esp32s31_radio_hci_tx_kick();
    if (free_direct)
        kfree_skb(skb);
    else if (!skb_queue_empty(&free_q))
        __skb_queue_purge(&free_q);
    return ret;
}
