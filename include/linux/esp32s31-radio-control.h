/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#ifndef ESP32S31_RADIO_CONTROL_H
/* Fixed Wi-Fi-only native RX layout, passed in radio task features. */
#define S31_RADIO_FEATURE_RX_LEAN16 (1U << 9)
#define ESP32S31_RADIO_CONTROL_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
#endif

/* Retry only before descriptor ownership passes to PP. Distinct causes
 * allow exact lock/slot events instead of a generic one-jiffy delay. */
#define S31_WIFI_TX_RETRY_LOCK (-16)
#define S31_WIFI_TX_RETRY_FLIGHT (-28)
/* Accepted source, but PP notification recovery ended its resource scope. */
#define S31_WIFI_TX_BATCH_CLOSED 0x10000

/* Fixed-width payload ABI.  No pointers or compiler-sized enums cross it. */
enum s31_wifi_control_op {
	S31_WIFI_AP_START = 1,
	S31_WIFI_AP_STOP = 2,
	S31_WIFI_MONITOR_START = 3,
	S31_WIFI_MONITOR_STOP = 4,
	S31_WIFI_SET_CHANNEL = 5,
	S31_WIFI_EAP_WRITE = 6,
	S31_WIFI_EAP_COMMIT = 7,
	S31_WIFI_EAP_CLEAR = 8,
	S31_WIFI_AP_DEAUTH = 9,
	S31_WIFI_SOFTMAC_START = 10,
	S31_WIFI_SOFTMAC_STOP = 11,
	S31_WIFI_SOFTMAC_RX_BA_ADD = 12,
	S31_WIFI_SOFTMAC_RX_BA_DEL = 13,
	S31_WIFI_SOFTMAC_EDCA = 14,
	S31_WIFI_SOFTMAC_RX_KEY_ADD = 15,
	S31_WIFI_SOFTMAC_RX_KEY_DEL = 16,
	S31_WIFI_SOFTMAC_HE_BSS = 17,
	S31_WIFI_SOFTMAC_BSSID_FILTER = 18,
	S31_WIFI_SOFTMAC_TX_HT_CAP = 19,
	S31_WIFI_SOFTMAC_TX_AGG_CAP = 20,
	S31_WIFI_SOFTMAC_TX_PEER_ADD = 21,
	S31_WIFI_SOFTMAC_TX_PEER_DEL = 22,
	S31_WIFI_SOFTMAC_TX_BA_ON = 23,
	S31_WIFI_SOFTMAC_TX_BA_OFF = 24,
	S31_WIFI_SOFTMAC_TX_BA_FLUSH = 25,
	S31_WIFI_SOFTMAC_TX_HE_CAP = 26,
	S31_WIFI_SOFTMAC_TX_HE9_CAP = 27,
	S31_WIFI_SOFTMAC_TX_VIEW_CAP = 28,
	S31_WIFI_SOFTMAC_COEX_BSS = 31,
	S31_WIFI_SOFTMAC_TX_BATCH_CAP = 33,
	S31_RADIO_SECURITY_CAP = 34,
	S31_RADIO_ECDSA_VERIFY = 35,
	S31_RADIO_DS_CAP = 36,
	S31_RADIO_DS_SIGN = 37,
	S31_WIFI_SOFTMAC_RX_TKIP_CAP = 38,
	S31_WIFI_SET_TX_POWER = 39,
	S31_WIFI_GET_TX_POWER = 40,
	S31_RADIO_WPAN_CAP = 48,
	S31_RADIO_WPAN_START = 49,
	S31_RADIO_WPAN_STOP = 50,
	S31_RADIO_WPAN_CHANNEL = 51,
	S31_RADIO_WPAN_FILTER = 52,
	S31_RADIO_WPAN_TX = 53,
	S31_RADIO_WPAN_ED = 54,
};

/* Exact association selection, independent of credential representation. */
#define S31_WIFI_AKM_OPEN 0U
#define S31_WIFI_AKM_PSK 1U
#define S31_WIFI_AKM_SAE 2U
#define S31_WIFI_AKM_EAP 3U
#define S31_WIFI_MFP_NO 0U
#define S31_WIFI_MFP_REQUIRED 1U
#define S31_WIFI_MFP_OPTIONAL 2U

/* Cold scan request, retained until the final native SCAN_DONE event. SSIDs
 * have a terminator for the SDK's string API; lengths remain explicit here. */
#define S31_WIFI_SCAN_MAX_SSIDS 4U
#define S31_WIFI_SCAN_MAX_IE 512U
struct s31_wifi_scan_params {
	uint16_t channels; /* Bits1..13, matching wifi_scan_channel_bitmap_t. */
	uint16_t passive_channels; /* Regulatory NO_IR subset of channels. */
	uint16_t dwell_ms;
	uint16_t ie_length;
	uint8_t n_ssids; /* Zero means passive; one empty SSID is active wildcard. */
	uint8_t has_bssid;
	uint8_t bssid[6];
	uint8_t ssid_length[S31_WIFI_SCAN_MAX_SSIDS];
	uint8_t ssid[S31_WIFI_SCAN_MAX_SSIDS][33];
	uint8_t ie[S31_WIFI_SCAN_MAX_IE];
};

enum s31_wifi_eap_field {
	S31_EAP_IDENTITY,
	S31_EAP_USERNAME,
	S31_EAP_PASSWORD,
	S31_EAP_CA,
	S31_EAP_DOMAIN,
	S31_EAP_CERT,
	S31_EAP_KEY,
	S31_EAP_FIELDS,
};

#define S31_WIFI_VENDOR_ID 0x18fe34U
#define S31_WIFI_VENDOR_EAP 1U
#define S31_EAP_CHUNK 512U
#define S31_EAP_MAX_FIELD 4095U

struct s31_wifi_control {
	uint32_t operation;
	uint8_t ssid[32];
	uint8_t ssid_length;
	uint8_t channel;
	uint8_t hidden;
	uint8_t max_connections;
	uint8_t password[64];
	uint8_t password_length;
	uint8_t has_psk;
	uint8_t mac[6];
	uint8_t psk[32];
	uint16_t beacon_interval;
	uint8_t dtim_period;
	uint8_t reserved;
	uint32_t field;
	uint32_t offset;
	uint32_t total;
	uint32_t length;
	uint8_t data[S31_EAP_CHUNK];
};

#define S31_RADIO_SECURITY_ABI 1U
#define S31_RADIO_ECDSA_MAX_BYTES 48U

/* Little-endian parameters for the shared ROM/IDF crypto owner. */
struct s31_radio_ecdsa_request {
	uint8_t digest[S31_RADIO_ECDSA_MAX_BYTES];
	uint8_t r[S31_RADIO_ECDSA_MAX_BYTES];
	uint8_t s[S31_RADIO_ECDSA_MAX_BYTES];
	uint8_t x[S31_RADIO_ECDSA_MAX_BYTES];
	uint8_t y[S31_RADIO_ECDSA_MAX_BYTES];
};

#define S31_RADIO_DS_ABI 1U
#define S31_RADIO_DS_BLOB_BYTES 1604U
#define S31_RADIO_DS_RSA_BYTES 512U
#define S31_RADIO_DS_SLOTS 5U

struct s31_radio_ds_payload {
	uint32_t key[S31_RADIO_DS_BLOB_BYTES / sizeof(uint32_t)];
	uint8_t message[S31_RADIO_DS_RSA_BYTES];
	uint8_t signature[S31_RADIO_DS_RSA_BYTES];
};

enum s31_radio_ds_status {
	S31_RADIO_DS_OK,
	S31_RADIO_DS_NO_KEY,
	S31_RADIO_DS_BAD_BLOB,
	S31_RADIO_DS_NO_MEMORY,
	S31_RADIO_DS_IO_ERROR,
};

#define S31_RADIO_WPAN_ABI 1U
#define S31_WPAN_MAX_PSDU 127U
#define S31_WPAN_FCS_BYTES 2U
#define S31_RADIO_IF_WPAN_RX 32U
#define S31_RADIO_IF_WPAN_TX 33U
#define S31_RADIO_IF_WPAN_ED 34U

/* Matching IEEE 802.15.4 status codes, independent of the vendor enum. */
#define S31_WPAN_TX_OK 0U
#define S31_WPAN_TX_CHANNEL_BUSY 1U
#define S31_WPAN_TX_NO_ACK 2U
#define S31_WPAN_TX_FAILED 3U

#define S31_WIFI_IF_STA 0U
#define S31_WIFI_IF_AP 1U
#define S31_WIFI_IF_MONITOR 2U
#define S31_WIFI_IF_SOFTMAC 3U
#define S31_WIFI_IF_TX_STATUS 4U
#define S31_WIFI_IF_SOFTMAC_VIEW 5U
#define S31_WIFI_IF_SOFTMAC_TX_VIEW 6U
#define S31_WIFI_IF_TX_BATCH_BEGIN 7U
#define S31_WIFI_IF_TX_BATCH_END 8U
#define S31_SOFTMAC_TX_BATCH_ABI 2U
#define S31_WIFI_TX_BATCH_MAX 16U
#define S31_SOFTMAC_START_RX_VIEW (1U << 2)
#define S31_SOFTMAC_START_RX_RA_FILTER (1U << 3)
#define S31_SOFTMAC_START_RX_DROP_ERRORS (1U << 4)
#define S31_SOFTMAC_START_RX_BSSID_FILTER (1U << 5)
#define S31_SOFTMAC_FRAME_MAX 4096U
/* Keep enough native submissions in flight to cover the controller completion window. */
#define S31_SOFTMAC_PENDING 64U
#define S31_SOFTMAC_TX_HE_RATE 0x40U /* HE-SU20, NSS1, GI1.6; low four bits MCS0..9. */
#define S31_SOFTMAC_TX_HT_RATE 0x80U /* TX status rate: low three bits are MCS. */
#define S31_SOFTMAC_KEY_RX_CCMP 1U
#define S31_SOFTMAC_KEY_TX_CCMP 2U /* Pairwise slot 4 only. */
/* Group-only ADD: data holds the 16-byte temporal key (not Michael keys);
 * offset is the 802.11 key ID and beacon_interval is an 8-bit RX token.
 * DEL may still use the existing generic slot-delete request. */
#define S31_SOFTMAC_KEY_RX_TKIP 4U
#define S31_SOFTMAC_TKIP_TK_LEN 16U
#define S31_SOFTMAC_TKIP_IV_LEN 8U
#define S31_SOFTMAC_TKIP_ICV_LEN 4U
#define S31_SOFTMAC_TKIP_MIC_LEN 8U
#define S31_SOFTMAC_GTK_SLOTS 4U
#define S31_SOFTMAC_TKIP_TOKEN_MAX 255U
#define S31_SOFTMAC_TX_MAC_CCMP 1U /* Bit0: Linux IV/PN, plaintext, no MIC tail. */

/* Cookie values, never pointers. Native little endian on the RV32 bridge. */
struct s31_softmac_tx_header {
	uint32_t cookie;
	uint32_t epoch;
	uint8_t rate_index;
	uint8_t reserved[3]; /* [0]=1 HT20 LGI, 2 HE-SU20 GI1.6; [1]=TID0 A-MPDU; [2]=odd CCMP key token or 0. */
};
/* Same-address-space RV32 private TX lease, not an IDF public API. Only the
 * CPU0 submitter may resolve token, and only during its current ring attempt.
 * Prefix covers the maximum supported 802.11 header plus CCMP IV fields. */
#define S31_SOFTMAC_TX_PREFIX 40U
struct s31_softmac_tx_view {
	struct s31_softmac_tx_header header;
	uint32_t token;
	uint32_t length;
	uint8_t prefix[S31_SOFTMAC_TX_PREFIX];
};
struct s31_softmac_tx_copy {
	uint32_t token;
	uint32_t destination;
	uint32_t length;
};
#define S31_SOFTMAC_RX_CCMP_VALID (1U << 4) /* CCMP MIC stripped; PN retained. */
#define S31_SOFTMAC_RX_TKIP_VALID (1U << 5) /* ICV stripped; IV/TSC and Michael retained. */
struct s31_softmac_rx_header {
	uint8_t rate_index;
	uint8_t encoding; /* 0=legacy, 1=HT, 2=HE SU; rate_index is MCS for HT/HE. */
	uint8_t flags; /* bits0..3=PHY, bit4=CCMP RX, bit5=TKIP RX. */
	uint8_t reserved; /* Nonzero group-key token only for TKIP RX. */
};
/* Borrowed native DMA frame. Valid only during the synchronous receive_aux
 * callback; the Linux consumer must copy before returning and never retain it.
 * Enabled by the matched native START capability. */
struct s31_softmac_rx_view {
	struct s31_softmac_rx_header header;
	const uint8_t *frame;
};
struct s31_softmac_tx_status {
	uint32_t cookie;
	uint8_t success;
	uint8_t rate;
	uint8_t attempts;
	uint8_t reserved;
};

#endif
