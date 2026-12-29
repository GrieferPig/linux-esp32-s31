/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ESP32S31_RADIO_COPY_H
#define _LINUX_ESP32S31_RADIO_COPY_H

#include <linux/unaligned.h>
#include <net/checksum.h>

/*
 * RV32 SRAM and PSRAM can have different alignments. Keep stores aligned
 * and never fetch bytes outside the borrowed span. Accumulate during the
 * copy to avoid a second PSRAM pass. The plain copy drops the sum at build
 * time. All callers pass non-overlapping, frame-sized buffers.
 */
static __always_inline __wsum s31_copy_frame(u8 *dst, const u8 *src,
					    unsigned int len, bool checksum)
{
	u32 prefix = 0, tail = 0;
	unsigned int lead = 0, shift = 0;
	u64 sum = 0;

	while (len && !IS_ALIGNED((unsigned long)dst, 4)) {
		u8 byte = *src++;

		*dst++ = byte;
		prefix |= (u32)byte << (lead++ * 8);
		len--;
	}

	if (IS_ALIGNED((unsigned long)src, 4)) {
		while (len >= 16) {
			const u32 *p = (const u32 *)src;
			u32 *q = (u32 *)dst;
			u32 a = p[0], b = p[1], c = p[2], d = p[3];

			q[0] = a;
			q[1] = b;
			q[2] = c;
			q[3] = d;
			sum += (u64)a + b + c + d;
			src += 16;
			dst += 16;
			len -= 16;
		}
		while (len >= 4) {
			u32 word = *(const u32 *)src;

			*(u32 *)dst = word;
			sum += word;
			src += 4;
			dst += 4;
			len -= 4;
		}
	} else if (IS_ALIGNED((unsigned long)src, 2)) {
		while (len >= 4) {
			const u16 *p = (const u16 *)src;
			u32 word = p[0] | ((u32)p[1] << 16);

			*(u32 *)dst = word;
			sum += word;
			src += 4;
			dst += 4;
			len -= 4;
		}
	} else {
		while (len >= 4) {
			u32 word = get_unaligned_le32(src);

			*(u32 *)dst = word;
			sum += word;
			src += 4;
			dst += 4;
			len -= 4;
		}
	}

	while (len--) {
		u8 byte = *src++;

		*dst++ = byte;
		tail |= (u32)byte << shift;
		shift += 8;
	}
	if (!checksum)
		return 0;
	sum += tail;
	return csum_block_add((__force __wsum)prefix,
			      csum_add((__force __wsum)lower_32_bits(sum),
				       (__force __wsum)upper_32_bits(sum)), lead);
}

#endif
