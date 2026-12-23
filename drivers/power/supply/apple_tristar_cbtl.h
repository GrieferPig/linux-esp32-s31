/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared CBTL161x (Tristar) I2C, capability-frame, and BrickID helpers.
 *
 * Copyright The Orchard Linux contributors
 */
#ifndef _APPLE_TRISTAR_CBTL_H
#define _APPLE_TRISTAR_CBTL_H

#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/string.h>
#include <linux/types.h>

#define CBTL_MUX_ROUTE			0x01
#define CBTL_MUX_STATE			0x03	/* also the BC1.2 excitation */
#define CBTL_CAP_STATUS			0x0c
#define CBTL_CAP_RESPONSE		0x20
#define CBTL_CAP_LEN			8

#define CBTL_STATUS_PRESENT		BIT(7)
#define CBTL_STATUS_ORIENT		BIT(6)
#define CBTL_STATUS_RESET		BIT(2)

/* Capability-frame routes, as decoded by the Tristar firmware */
enum cbtl_route {
	CBTL_ROUTE_NONE,
	CBTL_ROUTE_USB0,
	CBTL_ROUTE_UART0,
	CBTL_ROUTE_MBUS,
	CBTL_ROUTE_USBC,
	CBTL_ROUTE_UART2,
};

/* Mux routes per bank: D- and D+ through the USB-selected bank. */
static const u8 tristar_dminus[2][2] = { { 0x11, 0x1d }, { 0x10, 0xd0 } };
static const u8 tristar_dplus[2][2] = { { 0x11, 0x1c }, { 0x10, 0xc0 } };

static inline int cbtl_i2c_read(struct i2c_client *client, u8 reg, u8 *buf, u16 len)
{
	struct i2c_msg msgs[2] = {
		{ .addr = client->addr, .len = 1, .buf = &reg },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret = i2c_transfer(client->adapter, msgs, 2);

	return ret == 2 ? 0 : ret < 0 ? ret : -EIO;
}

static inline int cbtl_i2c_read_u8(struct i2c_client *client, u8 reg)
{
	u8 val;
	int ret = cbtl_i2c_read(client, reg, &val, 1);

	return ret ? ret : val;
}

static inline int cbtl_i2c_write(struct i2c_client *client, u8 reg, u8 value)
{
	u8 bytes[2] = { reg, value };
	struct i2c_msg msg = { .addr = client->addr, .len = 2, .buf = bytes };
	u8 readback;
	int ret;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	ret = cbtl_i2c_read(client, reg, &readback, 1);
	return ret ?: readback == value ? 0 : -EIO;
}

/* Forward CRC-8: seed 0xff, reflected polynomial 0x8c. */
static inline u8 cbtl_crc(const u8 *data, unsigned int len)
{
	unsigned int crc = 0xff, i, bit;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
	}
	return crc;
}

/*
 * Decode the routes of the accessory's capability response, as the Tristar
 * firmware's legacy branch and its helper do. Extended layouts and
 * unsuccessful multi-function routes are rejected. Returns false when the
 * layout is not understood.
 */
static inline bool cbtl_decode(u8 h0, u8 h2, u8 h3, unsigned int orientation,
			       enum cbtl_route *first, enum cbtl_route *second)
{
	bool usb = h0 & 0x18, uart = h0 & 0x03, mbus = h0 & 0x04;
	bool usbc = h2 & 0x08, uart2 = false;
	enum cbtl_route tags[2] = { CBTL_ROUTE_NONE, CBTL_ROUTE_NONE };
	unsigned int n = 0;

	if ((h0 & 0x20) || (orientation != 1 && orientation != 2))
		return false;
	/* The helper can replace the legacy flags; byte 2 bit 3 alone is not enough. */
	if (mbus) {
		if (usb && (h0 & 0x03) == 0x01 && (h3 & 0x70) == 0x20) {
			uart = false;
			mbus = false;
			usbc = false;
		} else if (usbc) {
			if (usb && (h0 & 0x03) == 0x02) {
				uart = false;
				mbus = false;
				usbc = false;
				uart2 = true;
			} else if ((h0 & 0x1b) == 0x1b) {
				usb = false;
				uart = false;
				usbc = false;
				uart2 = true;
			} else if ((h0 & 0x1b) == 0x0b) {
				usb = false;
				mbus = false;
				usbc = false;
				uart2 = true;
			}
		}
	}
	if (usb + uart + mbus + usbc + uart2 >= 3)
		return false;
	if (usb)
		tags[n++] = CBTL_ROUTE_USB0;
	if (uart)
		tags[n++] = CBTL_ROUTE_UART0;
	if (mbus)
		tags[n++] = CBTL_ROUTE_MBUS;
	if (usbc)
		tags[n++] = CBTL_ROUTE_USBC;
	if (uart2)
		tags[1] = CBTL_ROUTE_UART2;
	*first = tags[orientation == 2 ? 1 : 0];
	*second = tags[orientation == 2 ? 0 : 1];
	return true;
}

/*
 * Read the capability frame once. The status byte must be stable around the
 * response, and the response must carry the expected opcode and CRC.
 * On -EBADMSG, *orientation is still populated for legacy fallback probing.
 */
static inline int cbtl_read_capability(struct i2c_client *client, bool *usbc,
				       unsigned int *orientation)
{
	enum cbtl_route first, second;
	u8 packet[CBTL_CAP_LEN], before, after;
	int ret;

	ret = cbtl_i2c_read(client, CBTL_CAP_STATUS, &before, 1);
	if (ret)
		return ret;
	if ((before & (CBTL_STATUS_PRESENT | CBTL_STATUS_RESET)) !=
	    CBTL_STATUS_PRESENT)
		return -EAGAIN;
	ret = cbtl_i2c_read(client, CBTL_CAP_RESPONSE, packet, sizeof(packet));
	if (!ret)
		ret = cbtl_i2c_read(client, CBTL_CAP_STATUS, &after, 1);
	if (ret)
		goto out;
	if (before != after || packet[0] != 0x75) {
		ret = -EAGAIN;
		goto out;
	}
	*orientation = 1 + !!(after & CBTL_STATUS_ORIENT);
	if (cbtl_crc(packet, 7) != packet[7]) {
		ret = -EBADMSG;
		goto out;
	}
	if (!cbtl_decode(packet[1] & 0x3f, packet[3] & 0x08, packet[4] & 0x70,
			 *orientation, &first, &second)) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	*usbc = first == CBTL_ROUTE_USBC || second == CBTL_ROUTE_USBC;
out:
	/* The response can carry accessory identity; do not keep it. */
	memzero_explicit(packet, sizeof(packet));
	return ret;
}

/* Apple USB-A chargers: D+ and D- divider bands select the BrickID. */
static inline unsigned int tristar_brick_ma(unsigned int dp, unsigned int dm,
					    unsigned int *id)
{
	static const unsigned int brick_ma[9] = {
		500, 1000, 1000, 2100, 2400, 3000, 1000, 1000, 1000,
	};
	unsigned int p, m;

	if (dp < 1500 || dm < 1500)
		return 0;
	p = dp < 2184 ? 0 : dp < 2880 ? 1 : 2;
	m = dm < 2184 ? 0 : dm < 2880 ? 1 : 2;
	*id = 1 + 3 * p + m;
	return brick_ma[*id - 1];
}

static inline unsigned int tristar_cc_ma(unsigned int mv)
{
	return mv >= 1230 ? 3000 : mv >= 660 ? 1500 : 0;
}

#endif /* _APPLE_TRISTAR_CBTL_H */
