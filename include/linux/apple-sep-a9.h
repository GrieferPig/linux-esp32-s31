/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_SEP_A9_INTERNAL_H
#define _APPLE_SEP_A9_INTERNAL_H

#include <linux/types.h>
#include <linux/wait.h>
#include <uapi/linux/apple-sep.h>

/*
 * In-kernel SBIO bridge used by the A9 Mesa sensor driver.  The caller never
 * sees endpoint IDs, OOL buffers or mailbox tags: those remain owned by
 * sep-a9 and the same cfg_lock/GenericTransfer engine as debugfs xfer.
 */
int apple_sep_a9_sbio_transfer(u8 command, const void *input, size_t input_len,
			       void *output, size_t output_capacity,
			       size_t *output_len, u32 *sep_status);

/*
 * One unsolicited SBIO service word.  The SEP transport owns the queue; Mesa
 * may pop it only from process context, after SBIO has been selected.  There
 * is no payload pointer: the service word itself carries the complete event.
 * Only consume a tag whose bit is set in accepted_tags.
 */
#define APPLE_SEP_A9_NOTIFY_DEVICE_LIST 4

struct apple_sep_a9_notification {
	u64 sequence;
	u32 data;
	u16 value;
	u8 tag;
};

int apple_sep_a9_sbio_check_notifications(u32 accepted_tags);
int apple_sep_a9_sbio_next_notification(
	struct apple_sep_a9_notification *notification, u32 accepted_tags);

/* File operations serialize callers. The engine separately protects worker
 * snapshots. Acknowledge their generation only after a successful user copy.
 */
struct apple_sep_a9_bio_ops {
	void (*info)(void *priv, struct sep_bio_info *out);
	void (*list)(void *priv, struct sep_bio_list *out);
	int (*enrol)(void *priv, const struct sep_bio_enrol_start *req);
	int (*verify)(void *priv, const struct sep_bio_verify_start *req);
	int (*snapshot)(void *priv, unsigned int cmd, void *out, u64 *generation);
	void (*ack)(void *priv, u64 generation);
	bool (*ready)(void *priv);
	void (*cancel)(void *priv, bool closing);
	int (*delete)(void *priv, const struct sep_bio_delete *req); /* NULL = all */
	int (*blob)(void *priv, unsigned int cmd, u32 kind, void *data, u32 *len);
	int (*identities)(void *priv, struct sep_bio_a9_identities *ids, bool set);
};

int apple_sep_a9_bio_register(const struct apple_sep_a9_bio_ops *ops, void *priv,
			      wait_queue_head_t **wq);
void apple_sep_a9_bio_unregister(void *priv);
void apple_sep_a9_bio_dirty(void);
void apple_sep_a9_bio_sensor_ready(void);

#endif /* _APPLE_SEP_A9_INTERNAL_H */
