/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Lightning ID-bus master of the Tristar (CBTL1610) port controller.
 *
 * Copyright The Orchard Linux contributors
 */
#ifndef _APPLE_TRISTAR_IDBUS_H
#define _APPLE_TRISTAR_IDBUS_H

#include <linux/types.h>

struct i2c_client;

#define TRISTAR_IDBUS_ID_LEN		6
/* Longest SystemInfo string: 32 data bytes after opcode, type and length */
#define TRISTAR_IDBUS_INFO_MAX		32
/* Longest command: a SystemInfo packet */
#define TRISTAR_IDBUS_MAX_TX		(TRISTAR_IDBUS_INFO_MAX + 4)
/* Longest response, opcode to CRC */
#define TRISTAR_IDBUS_MAX_FRAME		33

/**
 * struct tristar_idbus - ID-bus master state
 * @client: the Tristar
 * @io_error: first I/O error of the current command sequence; every later
 *	      register access of that sequence is refused
 * @break_pending: a SystemInfo packet timed out; the next transfer starts
 *		   with an ID-bus BREAK
 * @last_ctrl: the control register as last read
 * @last_event: the event register as last read
 * @system_id: the host's system ID in GetID; 0 for the usual 0x0002
 *
 * The caller serializes all use of one instance with the other users of the
 * Tristar.
 */
struct tristar_idbus {
	struct i2c_client *client;
	int io_error;
	bool break_pending;
	u8 last_ctrl;
	u8 last_event;
	u16 system_id;
};

int tristar_idbus_status(struct tristar_idbus *ib);
int tristar_idbus_identify(struct tristar_idbus *ib, u8 *id);
int tristar_idbus_accessory_info(struct tristar_idbus *ib,
				 const u8 *model, unsigned int model_len,
				 const u8 *osversion, unsigned int osversion_len);
int tristar_idbus_power_handshake(struct tristar_idbus *ib, bool acc_on, bool need_vbus);
int tristar_idbus_host_info(struct tristar_idbus *ib,
			    const u8 *model, unsigned int model_len,
			    const u8 *osversion, unsigned int osversion_len);
int tristar_idbus_command(struct tristar_idbus *ib, const u8 *tx, unsigned int tx_len,
			  unsigned int rx_len, unsigned int wait_ms, u8 *frame);
u8 tristar_idbus_crc8(const u8 *buf, unsigned int len);

#endif /* _APPLE_TRISTAR_IDBUS_H */
