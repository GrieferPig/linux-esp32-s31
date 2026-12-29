/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/esp32s31-radio-copy.h>
#include <linux/ip.h>
#include <linux/tcp.h>
#include <linux/udp.h>
#include <net/ip.h>

/* Only mark a complete, single MSDU verified. mac80211 may otherwise
 * split or reassemble the frame after this copy.
 */
static u8 s31_sm_rx_copy_verified(u8 *dst, const u8 *src, unsigned int len,
				  u8 phy_flags)
{
	unsigned int llc, off, total, start, size;
	const struct iphdr *ip;
	const struct ieee80211_qos_hdr *hdr = (const void *)src;
	__le16 fc;
	__wsum sum;

	if (len < sizeof(struct ieee80211_qos_hdr))
		goto plain;
	fc = get_unaligned(&hdr->frame_control);
	if (!ieee80211_is_data_qos(fc) || !ieee80211_is_data_present(fc) ||
	    ieee80211_has_a4(fc) || ieee80211_has_morefrags(fc) ||
	    (le16_to_cpu(get_unaligned(&hdr->seq_ctrl)) & IEEE80211_SCTL_FRAG) ||
	    (le16_to_cpu(get_unaligned(&hdr->qos_ctrl)) & IEEE80211_QOS_CTL_A_MSDU_PRESENT))
		goto plain;

	llc = ieee80211_hdrlen(fc);
	if (ieee80211_has_protected(fc)) {
		if (!(phy_flags & S31_SOFTMAC_RX_CCMP_VALID))
			goto plain;
		llc += IEEE80211_CCMP_HDR_LEN;
	}
	off = llc + sizeof(rfc1042_header) + sizeof(__be16);
	start = off + sizeof(*ip);
	if (len < start || memcmp(src + llc, rfc1042_header, sizeof(rfc1042_header)) ||
	    get_unaligned_be16(src + off - 2) != ETH_P_IP)
		goto plain;

	/* The radio buffer need not be word aligned. */
	if (src[off] != 0x45 ||
	    (get_unaligned_be16(src + off + 6) & (IP_MF | IP_OFFSET)))
		goto plain;
	total = get_unaligned_be16(src + off + 2);
	if (total < sizeof(*ip) || total > len - off)
		goto plain;
	size = total - sizeof(*ip);
	switch (src[off + offsetof(struct iphdr, protocol)]) {
	case IPPROTO_TCP:
		if (size < sizeof(struct tcphdr))
			goto plain;
		break;
	case IPPROTO_UDP:
		if (size < sizeof(struct udphdr) ||
		    get_unaligned_be16(src + start + 4) != size)
			goto plain;
		break;
	default:
		goto plain;
	}

	s31_copy_frame(dst, src, start, false);
	sum = s31_copy_frame(dst + start, src + start, size, true);
	s31_copy_frame(dst + start + size, src + start + size,
		       len - start - size, false);
	ip = (const struct iphdr *)(dst + off);
	if (!csum_tcpudp_magic(get_unaligned(&ip->saddr), get_unaligned(&ip->daddr),
			       size, ip->protocol, sum))
		return CHECKSUM_UNNECESSARY;
	return CHECKSUM_NONE;

plain:
	s31_copy_frame(dst, src, len, false);
	return CHECKSUM_NONE;
}
