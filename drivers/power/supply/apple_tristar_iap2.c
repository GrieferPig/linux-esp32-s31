// SPDX-License-Identifier: GPL-2.0-only
/*
 * The ID-bus session of the Lightning USB 3 camera adapter (A1619).
 *
 * Unlike the older camera adapter, the USB 3 adapter does not start its
 * USB hub on identification alone. As iPadOS 17.7.11 does it, the host:
 *
 *   1. powers the adapter (ACC pin) and agrees on power with 0x72/0x70,
 *      setting the accessory-powered flag in 0x70;
 *   2. reads its strings (0x80), interface (0x76) and version (0x82) and
 *      sends its own model and OS version (0x84);
 *   3. opens the ID-bus bulk-data channel (0xb0-0xbf), which has two
 *      endpoints: an I2C bridge (function 3, a Cirrus CS46L21) and an
 *      ID-bus port (function 4);
 *   4. has the authentication chip behind the bridge sign a random
 *      challenge, and reads the signature back. Nothing is verified: the
 *      adapter's controller watches the bridge and starts iAP2 once the
 *      host has read the signature, in 32-byte reads as iOS does;
 *   5. answers the adapter's iAP2 link on the port endpoint: link sync,
 *      AuthenticationSucceeded, identification, the USB mode and power
 *      updates the adapter subscribes to. The adapter then sends
 *      StartUSBHostMode; the host says it is a USB host and routes the
 *      data lanes, and the adapter's hub attaches.
 *
 * Only that subset of iAP2 is implemented: one control session, messages
 * that fit one bulk-data frame from the host, no retransmission. The
 * adapter's identification carries its serial number; nothing from it is
 * logged or kept.
 *
 * Bulk-data frames (no CRC is checked; the frames carry their length):
 *   info       b0             -> b1 version count
 *   endpoint   b2 i           -> b3 i function(BE16)
 *   write      bd seq len rlen cmd ep data -> be seq flags cmd ep data,
 *              or ba seq ? status ep
 *   more       bf seq max     -> be seq flags cmd ep data
 *   read       bb seq max     -> bc seq flags cmd ep data, only when the
 *              adapter has data; else the command times out
 * flags: bit 7 more data follows (fetched with bf), bit 6 the adapter has
 * data for a read, bits 5-0 the data length. Write and read numbers count
 * separately from 1.
 *
 * Copyright The Orchard Linux contributors
 */

#include <linux/array_size.h>
#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "apple_tristar_idbus.h"
#include "apple_tristar_iap2.h"

/* Buffered iAP2 bytes: the adapter's longest message is its identification. */
#define TRISTAR_IAP2_BUF		512

/**
 * struct tristar_iap2 - session state
 * @dev: for messages
 * @ib: the ID-bus master; the caller serializes its use
 * @wseq: next bulk-data write sequence number
 * @rseq: next bulk-data read sequence number
 * @ep_bridge: the adapter's I2C-bridge endpoint (function 3), or -1
 * @ep_port: the adapter's ID-bus port endpoint (function 4), or -1
 * @buf: iAP2 bytes received, not yet parsed
 * @len: bytes in @buf
 * @tx_seq: our iAP2 link sequence number
 * @rx_seq: the adapter's last iAP2 link sequence number
 * @synced: the adapter's link SYN was answered
 * @linked: the link is up and identification was started
 * @session: the adapter's control session
 * @host_requested: the adapter asked for a USB host, and was told it has one
 * @source_ma: the charger on the adapter's power port, in mA, 0 without one
 * @sent_ma: @source_ma as last reported to the adapter
 * @power_subscribed: the adapter asked for power updates
 */
struct tristar_iap2 {
	struct device *dev;
	struct tristar_idbus *ib;
	u8 wseq;
	u8 rseq;
	int ep_bridge;
	int ep_port;
	u8 buf[TRISTAR_IAP2_BUF];
	unsigned int len;
	u8 tx_seq;
	u8 rx_seq;
	bool synced;
	bool linked;
	u8 session;
	bool host_requested;
	u16 source_ma;
	u16 sent_ma;
	bool power_subscribed;
};

/* ID-bus commands of the post-ID exchange */
#define IAP2_IDBUS_STRING		0x80
#define IAP2_IDBUS_GET_INTERFACE	0x76
#define IAP2_IDBUS_GET_VERSION		0x82
#define IAP2_IDBUS_GET_STATE		0x72
#define IAP2_STRING_LEN			31
#define IAP2_CMD_WAIT_MS		100
#define IAP2_READ_WAIT_MS		500

/* Bulk data */
#define BULK_INFO			0xb0
#define BULK_INFO_REPLY			0xb1
#define BULK_ENDPOINT			0xb2
#define BULK_ENDPOINT_REPLY		0xb3
#define BULK_STATUS			0xba
#define BULK_READ			0xbb
#define BULK_READ_REPLY			0xbc
#define BULK_WRITE			0xbd
#define BULK_WRITE_REPLY		0xbe
#define BULK_MORE			0xbf
#define BULK_FLAG_MORE			0x80
#define BULK_FLAG_LEN			0x3f
#define BULK_HDR			5	/* reply opcode, seq, flags, cmd, ep */
#define BULK_MAX_RX			32	/* the frame the host offers */
#define BULK_MAX_DATA			(BULK_MAX_RX - BULK_HDR)
#define BULK_MAX_WRITE			(TRISTAR_IDBUS_MAX_TX - 6)
#define BULK_FN_BRIDGE			3
#define BULK_FN_PORT			4
#define BULK_WRITE_WAIT_MS		500
#define BULK_READ_WAIT_MS		200

/* The I2C bridge (CS46L21) */
#define BRIDGE_I2C			0x71
#define BRIDGE_I2C_OK			0x04

/* The authentication chip (Authentication 2.0) behind the bridge */
#define AUTH_ADDR			0x10
#define AUTH_CONTROL			0x10	/* write 1: sign; read: status */
#define AUTH_SIG_LEN			0x11
#define AUTH_SIG			0x12
#define AUTH_CHALLENGE_LEN		0x20
#define AUTH_CHALLENGE			0x21
#define AUTH_CHALLENGE_BYTES		20
#define AUTH_SIG_MAX			128
#define AUTH_SIG_CHUNK			32	/* iOS's reads; more than one bulk frame */
#define AUTH_SIGN_MS			200

/* The port endpoint: 1 host to adapter, 2 adapter to host */
#define PORT_SEND			0x01
#define PORT_RECV			0x02

/* iAP2 link */
#define IAP2_SOF0			0xff
#define IAP2_SOF1			0x5a
#define IAP2_HDR			9
#define IAP2_SYN			0x80
#define IAP2_ACK			0x40
#define IAP2_FIRST_SEQ			0x2b
#define IAP2_SESSION_CONTROL		0

/* iAP2 messages */
#define IAP2_MSG_START			0x4040
#define IAP2_AUTH_SUCCEEDED		0xaa05
#define IAP2_START_IDENT		0x1d00
#define IAP2_IDENT_INFO			0x1d01
#define IAP2_IDENT_ACCEPTED		0x1d02
#define IAP2_START_HOST_MODE		0x7e00
#define IAP2_USB_MODE_CHANGE		0x7e01
#define IAP2_START_POWER_UPDATES	0xae00
#define IAP2_POWER_UPDATE		0xae01
#define IAP2_POWER_SOURCE_UPDATE	0xae03

/*
 * PowerUpdate parameters as iPadOS 17.7.11 sends them to the USB 3 camera
 * adapter (names are guesses from the values): 9 the
 * charger's voltage on the adapter's power port and 8 its current, 12 a
 * limit (0xffff without a charger, 20 with one), 3 the current the adapter
 * may use for its USB ports and 10 a second current. With a charger, the
 * adapter asks with PowerSourceUpdate parameter 5, and powers its ports
 * once the host has answered with 3.
 */
#define IAP2_PWR_PORT_MA		3
#define IAP2_PWR_SOURCE_MA		8
#define IAP2_PWR_SOURCE_MV		9
#define IAP2_PWR_MORE_MA		10
#define IAP2_PWR_LIMIT			12
#define IAP2_PSRC_REQUEST		5
#define IAP2_SOURCE_MV			5000
#define IAP2_SOURCE_LIMIT		20
#define IAP2_PORT_MA			900
#define IAP2_MORE_MA			1100

static const u8 iap2_detect[] = { 0xff, 0x55, 0x02, 0x00, 0xee, 0x10 };

/* ---- Bulk data ---- */

static int bulk_write(struct tristar_iap2 *s, int ep, u8 cmd, const u8 *data,
		      unsigned int len, u8 *out, unsigned int out_max,
		      unsigned int *out_len)
{
	u8 tx[TRISTAR_IDBUS_MAX_TX], frame[TRISTAR_IDBUS_MAX_FRAME];
	unsigned int r = min_t(unsigned int, out_max, BULK_MAX_DATA), got = 0, n;
	u8 flags;
	int ret;

	if (ep < 0)
		return -ENODEV;
	if (len > BULK_MAX_WRITE)
		return -EMSGSIZE;
	tx[0] = BULK_WRITE;
	tx[1] = s->wseq++;
	tx[2] = len;
	tx[3] = r;
	tx[4] = cmd;
	tx[5] = ep;
	memcpy(tx + 6, data, len);
	ret = tristar_idbus_command(s->ib, tx, len + 6, r + BULK_HDR, BULK_WRITE_WAIT_MS, frame);
	while (!ret) {
		if (frame[0] == BULK_STATUS) {
			ret = -EIO;
			break;
		}
		flags = frame[2];
		n = flags & BULK_FLAG_LEN;
		/* Each MORE must bring data we asked for: that bounds the loop. */
		if (frame[0] != BULK_WRITE_REPLY || n > BULK_MAX_DATA || n > out_max - got ||
		    ((flags & BULK_FLAG_MORE) && !n)) {
			ret = -EPROTO;
			break;
		}
		if (out)
			memcpy(out + got, frame + BULK_HDR, n);
		got += n;
		if (!(flags & BULK_FLAG_MORE))
			break;
		tx[0] = BULK_MORE;
		tx[1] = s->wseq++;
		tx[2] = BULK_MAX_DATA;
		ret = tristar_idbus_command(s->ib, tx, 3, BULK_MAX_RX, BULK_WRITE_WAIT_MS, frame);
	}
	memzero_explicit(tx, sizeof(tx));
	memzero_explicit(frame, sizeof(frame));
	if (!ret && out_len)
		*out_len = got;
	return ret;
}

/* Returns the data length, or -ETIMEDOUT when the adapter has nothing to send. */
static int bulk_read(struct tristar_iap2 *s, unsigned int wait_ms, int *ep, u8 *cmd, u8 *out)
{
	u8 tx[3] = { BULK_READ, s->rseq, BULK_MAX_DATA }, frame[TRISTAR_IDBUS_MAX_FRAME];
	int ret;

	ret = tristar_idbus_command(s->ib, tx, sizeof(tx), BULK_MAX_RX, wait_ms, frame);
	if (ret)
		goto out;
	ret = frame[2] & BULK_FLAG_LEN;
	if (frame[0] == BULK_STATUS) {
		ret = -ECONNRESET;
	} else if (frame[0] != BULK_READ_REPLY || frame[1] != s->rseq || ret > BULK_MAX_DATA) {
		ret = -EPROTO;
	} else {
		s->rseq++;
		*cmd = frame[3];
		*ep = frame[4];
		memcpy(out, frame + BULK_HDR, ret);
	}
out:
	memzero_explicit(frame, sizeof(frame));
	return ret;
}

static int bulk_open(struct tristar_iap2 *s)
{
	u8 tx[2], frame[TRISTAR_IDBUS_MAX_FRAME];
	unsigned int i, count;
	int ret;

	tx[0] = BULK_INFO;
	ret = tristar_idbus_command(s->ib, tx, 1, 3, IAP2_CMD_WAIT_MS, frame);
	if (ret)
		return ret;
	if (frame[0] != BULK_INFO_REPLY ||
	    tristar_idbus_crc8(frame, 3) != frame[3])
		return -EPROTO;
	count = frame[2];
	s->ep_bridge = -1;
	s->ep_port = -1;
	for (i = 0; i < count && i < 8; i++) {
		tx[0] = BULK_ENDPOINT;
		tx[1] = i;
		ret = tristar_idbus_command(s->ib, tx, 2, 4, IAP2_CMD_WAIT_MS, frame);
		if (ret)
			return ret;
		if (frame[0] != BULK_ENDPOINT_REPLY || frame[1] != i ||
		    tristar_idbus_crc8(frame, 4) != frame[4])
			return -EPROTO;
		switch (frame[2] << 8 | frame[3]) {
		case BULK_FN_BRIDGE:
			s->ep_bridge = i;
			break;
		case BULK_FN_PORT:
			s->ep_port = i;
			break;
		}
	}
	return s->ep_bridge >= 0 && s->ep_port >= 0 ? 0 : -ENODEV;
}

/* ---- The I2C bridge and the authentication chip ---- */

/* One bridge transaction: write @wlen bytes, then read @rlen into @r. */
static int bridge_i2c(struct tristar_iap2 *s, u8 addr, const u8 *w, unsigned int wlen,
		      u8 *r, unsigned int rlen)
{
	u8 req[BULK_MAX_WRITE], reply[AUTH_SIG_CHUNK + 1];
	unsigned int got;
	int ret;

	if (wlen + 2 > sizeof(req) || rlen + 1 > sizeof(reply))
		return -EMSGSIZE;
	req[0] = addr;
	req[1] = rlen;
	memcpy(req + 2, w, wlen);
	ret = bulk_write(s, s->ep_bridge, BRIDGE_I2C, req, wlen + 2, reply, rlen + 1, &got);
	if (!ret && (got != rlen + 1 || reply[0] != BRIDGE_I2C_OK))
		ret = -EIO;
	if (!ret && rlen)
		memcpy(r, reply + 1, rlen);
	memzero_explicit(reply, sizeof(reply));
	return ret;
}

/* As iOS reads the chip: the register pointer in one transaction, the data in the next. */
static int auth_read(struct tristar_iap2 *s, u8 reg, u8 *buf, unsigned int len)
{
	int ret = bridge_i2c(s, AUTH_ADDR, &reg, 1, NULL, 0);

	return ret ?: bridge_i2c(s, AUTH_ADDR, NULL, 0, buf, len);
}

static int authenticate(struct tristar_iap2 *s)
{
	u8 buf[1 + AUTH_CHALLENGE_BYTES], sig[AUTH_SIG_CHUNK];
	unsigned int sig_len, done, n;
	int ret;

	buf[0] = AUTH_CHALLENGE_LEN;
	buf[1] = 0;
	buf[2] = AUTH_CHALLENGE_BYTES;
	ret = bridge_i2c(s, AUTH_ADDR, buf, 3, NULL, 0);
	if (ret)
		return ret;
	buf[0] = AUTH_CHALLENGE;
	get_random_bytes(buf + 1, AUTH_CHALLENGE_BYTES);
	ret = bridge_i2c(s, AUTH_ADDR, buf, 1 + AUTH_CHALLENGE_BYTES, NULL, 0);
	memzero_explicit(buf, sizeof(buf));
	if (ret)
		return ret;
	buf[0] = AUTH_CONTROL;
	buf[1] = 1;
	ret = bridge_i2c(s, AUTH_ADDR, buf, 2, NULL, 0);
	if (ret)
		return ret;
	msleep(AUTH_SIGN_MS);

	ret = auth_read(s, AUTH_CONTROL, buf, 1);
	if (ret)
		return ret;
	dev_dbg(s->dev, "USB 3 camera adapter: authentication status %#04x\n", buf[0]);
	ret = auth_read(s, AUTH_SIG_LEN, buf, 2);
	if (ret)
		return ret;
	sig_len = min_t(unsigned int, buf[0] << 8 | buf[1], AUTH_SIG_MAX);
	ret = bridge_i2c(s, AUTH_ADDR, (const u8[]){ AUTH_SIG }, 1, NULL, 0);
	for (done = 0; !ret && done < sig_len; done += n) {
		n = min_t(unsigned int, sig_len - done, AUTH_SIG_CHUNK);
		ret = bridge_i2c(s, AUTH_ADDR, NULL, 0, sig, n);
	}
	memzero_explicit(sig, sizeof(sig));
	return ret;
}

/* ---- iAP2 ---- */

static u8 iap2_checksum(const u8 *buf, unsigned int len)
{
	u8 sum = 0;

	while (len--)
		sum += *buf++;
	return -sum;
}

static int iap2_send(struct tristar_iap2 *s, const u8 *data, unsigned int len)
{
	return bulk_write(s, s->ep_port, PORT_SEND, data, len, NULL, 0, NULL);
}

static int iap2_packet(struct tristar_iap2 *s, u8 ctrl, u8 session, const u8 *payload,
		       unsigned int len)
{
	u8 p[BULK_MAX_WRITE];
	unsigned int n = IAP2_HDR + (len ? len + 1 : 0);

	if (n > sizeof(p))
		return -EMSGSIZE;
	p[0] = IAP2_SOF0;
	p[1] = IAP2_SOF1;
	p[2] = n >> 8;
	p[3] = n;
	p[4] = ctrl;
	p[5] = s->tx_seq;
	p[6] = s->rx_seq;
	p[7] = session;
	p[8] = iap2_checksum(p, 8);
	if (len) {
		memcpy(p + IAP2_HDR, payload, len);
		p[IAP2_HDR + len] = iap2_checksum(payload, len);
	}
	return iap2_send(s, p, n);
}

static int iap2_message(struct tristar_iap2 *s, u16 id, const u8 *params, unsigned int len)
{
	u8 m[BULK_MAX_WRITE];
	unsigned int n = 6 + len;

	if (n > sizeof(m))
		return -EMSGSIZE;
	m[0] = IAP2_MSG_START >> 8;
	m[1] = IAP2_MSG_START & 0xff;
	m[2] = n >> 8;
	m[3] = n;
	m[4] = id >> 8;
	m[5] = id;
	memcpy(m + 6, params, len);
	s->tx_seq++;
	return iap2_packet(s, IAP2_ACK, s->session, m, n);
}

/* USBModeChangeNotification: parameter 0 for the device mode, 1 for the host. */
static int iap2_usb_mode(struct tristar_iap2 *s, bool host)
{
	const u8 p[] = { 0x00, 0x04, 0x00, host };

	return iap2_message(s, IAP2_USB_MODE_CHANGE, p, sizeof(p));
}

/*
 * The power updates iOS sends when the adapter subscribes: the
 * accessory-power parameters 9 and 8, then 10, 11, 12 (0xffff) and 3.
 */
static int iap2_power_updates(struct tristar_iap2 *s)
{
	static const u8 first[] = { 0x00, 0x06, 0x00, 0x09, 0x00, 0x00,
				    0x00, 0x06, 0x00, 0x08, 0x00, 0x00 };
	static const struct {
		u8 id;
		u16 val;
	} more[] = { { 10, 0 }, { 11, 0 }, { 12, 0xffff }, { 3, 0 } };
	unsigned int i;
	int ret;

	ret = iap2_message(s, IAP2_POWER_UPDATE, first, sizeof(first));
	for (i = 0; !ret && i < ARRAY_SIZE(more); i++) {
		const u8 p[] = { 0x00, 0x06, 0x00, more[i].id, more[i].val >> 8, more[i].val };

		ret = iap2_message(s, IAP2_POWER_UPDATE, p, sizeof(p));
	}
	return ret;
}

static int iap2_power_param(struct tristar_iap2 *s, u8 id, u16 val)
{
	const u8 p[] = { 0x00, 0x06, 0x00, id, val >> 8, val };

	return iap2_message(s, IAP2_POWER_UPDATE, p, sizeof(p));
}

/* Tell the adapter about the charger on its power port, as iOS does. */
static int iap2_power_source(struct tristar_iap2 *s)
{
	u16 ma = s->source_ma;
	const u8 p[] = { 0x00, 0x06, 0x00, IAP2_PWR_SOURCE_MV,
			 (ma ? IAP2_SOURCE_MV : 0) >> 8, (ma ? IAP2_SOURCE_MV : 0) & 0xff,
			 0x00, 0x06, 0x00, IAP2_PWR_SOURCE_MA, ma >> 8, ma & 0xff };
	int ret;

	ret = iap2_message(s, IAP2_POWER_UPDATE, p, sizeof(p));
	if (!ret)
		ret = iap2_power_param(s, IAP2_PWR_LIMIT, ma ? IAP2_SOURCE_LIMIT : 0xffff);
	if (!ret && !ma)
		ret = iap2_power_param(s, IAP2_PWR_PORT_MA, 0);
	if (!ret) {
		s->sent_ma = ma;
		dev_dbg(s->dev, "USB 3 camera adapter: power source %u mA\n", ma);
	}
	return ret;
}

/* PowerSourceUpdate: the adapter asks for port power with parameter 5. */
static int iap2_power_request(struct tristar_iap2 *s, const u8 *m, unsigned int len)
{
	unsigned int k = 6, n;
	int ret;

	for (; k + 4 <= len; k += n) {
		n = max(4U, (unsigned int)(m[k] << 8 | m[k + 1]));
		if (n > len - k)
			return 0;
		if ((m[k + 2] << 8 | m[k + 3]) != IAP2_PSRC_REQUEST)
			continue;
		if (!s->sent_ma)
			return 0;
		ret = iap2_power_param(s, IAP2_PWR_PORT_MA, IAP2_PORT_MA);
		if (!ret)
			ret = iap2_power_param(s, IAP2_PWR_MORE_MA, IAP2_MORE_MA);
		dev_dbg(s->dev, "USB 3 camera adapter: port power %u mA (%d)\n",
			IAP2_PORT_MA, ret);
		return ret;
	}
	return 0;
}

static int iap2_handle_message(struct tristar_iap2 *s, const u8 *m, unsigned int len)
{
	unsigned int mlen;
	u16 id;
	int ret;

	if (len < 6 || (m[0] << 8 | m[1]) != IAP2_MSG_START)
		return 0;
	/* A long message (the identification) continues in the next packets: use what came. */
	mlen = m[2] << 8 | m[3];
	if (mlen < 6)
		return 0;
	len = min(len, mlen);
	id = m[4] << 8 | m[5];
	switch (id) {
	case IAP2_IDENT_INFO:
		/* Names and the adapter's serial number: accepted, not kept. */
		ret = iap2_message(s, IAP2_IDENT_ACCEPTED, NULL, 0);
		return ret ?: iap2_usb_mode(s, false);
	case IAP2_START_POWER_UPDATES:
		s->power_subscribed = true;
		return iap2_power_updates(s);
	case IAP2_POWER_SOURCE_UPDATE:
		return iap2_power_request(s, m, len);
	case IAP2_START_HOST_MODE:
		/*
		 * Say so before the data lanes move: the ID bus stopped
		 * answering when the lanes were routed first.
		 */
		ret = iap2_usb_mode(s, true);
		if (!ret)
			s->host_requested = true;
		return ret;
	default:
		dev_dbg(s->dev, "USB 3 camera adapter: iAP2 message %#06x\n", id);
		return 0;
	}
}

static int iap2_handle_packet(struct tristar_iap2 *s, const u8 *p, unsigned int n)
{
	const u8 *payload = p + IAP2_HDR;
	unsigned int len = n > IAP2_HDR ? n - IAP2_HDR - 1 : 0;
	unsigned int i;
	u8 ctrl = p[4];
	int ret;

	if (iap2_checksum(p, 8) != p[8] ||
	    (len && iap2_checksum(payload, len) != payload[len]))
		return 0;
	if (ctrl & IAP2_SYN) {
		/* Take the adapter's link parameters as they are; find its control session. */
		s->rx_seq = p[5];
		for (i = 10; i + 3 <= len; i += 3)
			if (payload[i + 1] == IAP2_SESSION_CONTROL)
				s->session = payload[i];
		ret = iap2_packet(s, IAP2_SYN | IAP2_ACK, 0, payload, len);
		if (!ret)
			s->synced = true;
		return ret;
	}
	if (!len) {
		if (!(ctrl & IAP2_ACK) || !s->synced || s->linked)
			return 0;
		/* Link up. Authentication was done through the bridge. */
		s->linked = true;
		dev_dbg(s->dev, "USB 3 camera adapter: iAP2 link up\n");
		ret = iap2_message(s, IAP2_AUTH_SUCCEEDED, NULL, 0);
		return ret ?: iap2_message(s, IAP2_START_IDENT, NULL, 0);
	}
	dev_dbg(s->dev, "USB 3 camera adapter: iAP2 packet seq %u ack %u (ours %u)%s\n",
		p[5], p[6], s->tx_seq, p[5] == s->rx_seq ? " again" : "");
	s->rx_seq = p[5];
	ret = iap2_packet(s, IAP2_ACK, 0, NULL, 0);
	if (ret)
		return ret;
	if (p[7] != s->session)
		return 0;
	return iap2_handle_message(s, payload, len);
}

static int iap2_feed(struct tristar_iap2 *s, const u8 *data, unsigned int len)
{
	unsigned int n, skip;
	u8 *sof;
	int ret;

	if (len > sizeof(s->buf) - s->len) {
		memzero_explicit(s->buf, s->len);
		s->len = 0;
	}
	len = min_t(unsigned int, len, sizeof(s->buf));
	memcpy(s->buf + s->len, data, len);
	s->len += len;

	while (s->len) {
		if (s->len >= sizeof(iap2_detect) &&
		    !memcmp(s->buf, iap2_detect, sizeof(iap2_detect))) {
			/* The link detect sequence: answer with the same. */
			skip = sizeof(iap2_detect);
			ret = iap2_send(s, iap2_detect, sizeof(iap2_detect));
			goto consume;
		}
		sof = memchr(s->buf + 1, IAP2_SOF0, s->len - 1);
		if (s->buf[0] != IAP2_SOF0) {
			skip = sof ? sof - s->buf : s->len;
			ret = 0;
			goto consume;
		}
		if (s->len < 2)
			return 0;
		if (s->buf[1] != IAP2_SOF1) {
			/* A detect sequence still arriving, or garbage. */
			if (s->buf[1] == iap2_detect[1] && s->len < sizeof(iap2_detect))
				return 0;
			skip = 1;
			ret = 0;
			goto consume;
		}
		if (s->len < IAP2_HDR)
			return 0;
		n = s->buf[2] << 8 | s->buf[3];
		if (n < IAP2_HDR || n > sizeof(s->buf)) {
			skip = 1;
			ret = 0;
			goto consume;
		}
		if (s->len < n)
			return 0;
		skip = n;
		ret = iap2_handle_packet(s, s->buf, n);
consume:
		memmove(s->buf, s->buf + skip, s->len - skip);
		s->len -= skip;
		memzero_explicit(s->buf + s->len, skip);
		if (ret)
			return ret;
	}
	return 0;
}

/* ---- Session ---- */

/* A new session; what an adapter sends is cleared again in tristar_iap2_destroy(). */
static struct tristar_iap2 *tristar_iap2_create(struct device *dev, struct tristar_idbus *ib)
{
	struct tristar_iap2 *s = kzalloc_obj(*s);

	if (!s)
		return NULL;
	s->dev = dev;
	s->ib = ib;
	s->wseq = 1;
	s->rseq = 1;
	s->ep_bridge = -1;
	s->ep_port = -1;
	s->tx_seq = IAP2_FIRST_SEQ;
	return s;
}

static void tristar_iap2_destroy(struct tristar_iap2 *s)
{
	kfree_sensitive(s);
}

/*
 * Steps 1 to 4. The adapter must be powered, and must have been unpowered
 * for two seconds or more before: its controller starts the session only
 * from a fresh start. The caller holds the Tristar.
 */
static int tristar_iap2_start(struct tristar_iap2 *s, const u8 *model, unsigned int model_len,
			      const u8 *osversion, unsigned int osversion_len)
{
	static const u8 reads[][6] = {
		{ IAP2_IDBUS_STRING, 0, 0, 0, 0, IAP2_STRING_LEN },
		{ IAP2_IDBUS_GET_INTERFACE },
		{ IAP2_IDBUS_STRING, 1, 0, 0, 0, IAP2_STRING_LEN },
		{ IAP2_IDBUS_STRING, 2, 0, 0, 0, IAP2_STRING_LEN },
		{ IAP2_IDBUS_GET_VERSION },
	};
	static const u8 rx_len[] = { IAP2_STRING_LEN + 1, 11, IAP2_STRING_LEN + 1,
				     IAP2_STRING_LEN + 1, 7 };
	u8 frame[TRISTAR_IDBUS_MAX_FRAME];
	unsigned int i;
	int ret;

	ret = tristar_idbus_power_handshake(s->ib, true, false);
	if (ret) {
		dev_dbg(s->dev, "USB 3 camera adapter: power request: %d\n", ret);
		return ret;
	}
	msleep(300);
	for (i = 0; i < ARRAY_SIZE(reads); i++) {
		unsigned int tx_len = reads[i][0] == IAP2_IDBUS_STRING ? 6 : 1;

		/*
		 * The answers are not needed, only the exchange. The adapter
		 * may leave the first string unanswered after power-up; go on
		 * as iOS does.
		 */
		ret = tristar_idbus_command(s->ib, reads[i], tx_len, rx_len[i],
					    IAP2_READ_WAIT_MS, frame);
		if (ret == -ETIMEDOUT)
			dev_dbg(s->dev, "USB 3 camera adapter: command %#04x unanswered\n",
				reads[i][0]);
		else if (ret)
			break;
	}
	if (!ret || ret == -ETIMEDOUT)
		ret = tristar_idbus_host_info(s->ib, model, model_len, osversion, osversion_len);
	if (!ret)
		ret = tristar_idbus_command(s->ib, (const u8[]){ IAP2_IDBUS_GET_STATE }, 1, 5,
					    IAP2_CMD_WAIT_MS, frame);
	memzero_explicit(frame, sizeof(frame));
	if (ret)
		return ret;

	for (i = 0; i < 3; i++) {
		ret = bulk_open(s);
		if (ret != -ETIMEDOUT)
			break;
		msleep(500);
	}
	if (ret) {
		dev_dbg(s->dev, "USB 3 camera adapter: bulk data: %d\n", ret);
		return ret;
	}
	ret = authenticate(s);
	if (ret)
		dev_dbg(s->dev, "USB 3 camera adapter: authentication: %d\n", ret);
	return ret;
}

/* Read and answer what the adapter sent; see tristar_iap2_poll(). */
static int tristar_iap2_read(struct tristar_iap2 *s, unsigned int budget_ms, u16 source_ma)
{
	unsigned long end = jiffies + msecs_to_jiffies(budget_ms);
	u8 data[BULK_MAX_DATA], cmd;
	int ret, ep;

	s->source_ma = source_ma;
	if (s->power_subscribed && s->source_ma != s->sent_ma) {
		ret = iap2_power_source(s);
		if (ret)
			return ret;
	}
	do {
		ret = bulk_read(s, BULK_READ_WAIT_MS, &ep, &cmd, data);
		if (ret == -ETIMEDOUT)
			return 0;
		if (ret < 0)
			return ret;
		if (ep == s->ep_port && cmd == PORT_RECV && ret)
			ret = iap2_feed(s, data, ret);
		else
			ret = 0;
		memzero_explicit(data, sizeof(data));
		if (ret)
			return ret;
	} while (time_before(jiffies, end));
	return 0;
}

/**
 * tristar_iap2_poll - read and answer what the adapter sent
 * @s: session
 * @budget_ms: keep reading while data comes, for up to this long
 * @source_ma: the charger on the adapter's power port, in mA, 0 without one
 * @host_requested: set once the adapter asked for a USB host
 *
 * Each read that finds nothing costs one bulk-data read time-out (200 ms).
 * The caller holds the Tristar.
 *
 * Return: 0, or -errno; -ETIMEDOUT is not an error.
 */
static int tristar_iap2_poll(struct tristar_iap2 *s, unsigned int budget_ms, u16 source_ma,
			     bool *host_requested)
{
	int ret = tristar_iap2_read(s, budget_ms, source_ma);

	*host_requested = s->host_requested;
	return ret;
}

static const struct tristar_iap2_ops tristar_iap2_ops = {
	.create = tristar_iap2_create,
	.destroy = tristar_iap2_destroy,
	.start = tristar_iap2_start,
	.poll = tristar_iap2_poll,
};

static int tristar_iap2_probe(struct auxiliary_device *adev,
			      const struct auxiliary_device_id *id)
{
	tristar_accessory_set_iap2(adev, &tristar_iap2_ops);
	return 0;
}

static void tristar_iap2_remove(struct auxiliary_device *adev)
{
	tristar_accessory_set_iap2(adev, NULL);
}

static const struct auxiliary_device_id tristar_iap2_id_table[] = {
	{ .name = "apple_tristar_charger." TRISTAR_IAP2_DEV_NAME },
	{}
};
MODULE_DEVICE_TABLE(auxiliary, tristar_iap2_id_table);

static struct auxiliary_driver tristar_iap2_driver = {
	.probe = tristar_iap2_probe,
	.remove = tristar_iap2_remove,
	.id_table = tristar_iap2_id_table,
};
module_auxiliary_driver(tristar_iap2_driver);

MODULE_DESCRIPTION("Apple Lightning USB 3 camera adapter ID-bus session");
MODULE_LICENSE("GPL");
