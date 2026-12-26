/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Pure Apple NVRAM 8 KiB image + canonical DER SEP Anti-Replay Token (ART)
 * parser, policy checker, and rebuilder.
 *
 * Self-contained so both drivers/block/asp.c and offline host ASan/UBSan test
 * harnesses compile and exercise the exact same validation code.
 */
#ifndef _APPLE_ASP_NVRAM_ART_H
#define _APPLE_ASP_NVRAM_ART_H

#ifndef APPLE_NVRAM_ART_HOST_TEST
#include <linux/apple-asp-nvram.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#endif

#define APPLE_NVRAM_VARS_OFF	0x30U
#define APPLE_NVRAM_FREE_OFF	0x820U
#define APPLE_NVRAM_ART_KEY	"com.apple.System.sep.art="
#define APPLE_NVRAM_ART_KEY_LEN	25U

/* >>> APPLE_NVRAM_ART_CORE_BEGIN */

struct apple_art_parsed {
	size_t len;
	u64 counter;
	size_t hash_off;	/* 20-byte SHA-1 of boot ticket */
	size_t head_end;	/* end of fixed prefix before subcounter SET */
	size_t set_off;		/* start of subcounter SET payload */
	size_t set_len;
};

struct apple_nvram_parsed {
	u32 generation;
	size_t art_pos;		/* offset of escaped ART value in raw[8192] */
	size_t art_len;		/* byte length of escaped ART value */
	size_t vars_end;	/* offset of terminating empty NUL in common */
	u8 tok_der[APPLE_NVRAM_ART_MAX];
	struct apple_art_parsed tok;
};

static u32 apple_nvram_adler32(const u8 *p, size_t n)
{
	u32 a = 1, b = 0;

	while (n--) {
		a = (a + *p++) % 65521U;
		b = (b + a) % 65521U;
	}
	return (b << 16) | a;
}

static bool apple_nvram_mem_is_zero(const u8 *p, const u8 *end)
{
	while (p < end) {
		if (*p++)
			return false;
	}
	return true;
}

static bool apple_nvram_header_ok(const u8 *h, u8 sig, u32 size,
				  const char name[12])
{
	u32 sum = sig;
	u32 hdr_size;
	int i;

	for (i = 2; i < 16; i++)
		sum += h[i];
	while (sum > 255U)
		sum = (sum & 255U) + (sum >> 8);
	hdr_size = ((u32)h[2] | ((u32)h[3] << 8)) * 16U;
	return h[0] == sig && h[1] == (u8)sum && hdr_size == size &&
	       memcmp(h + 4, name, 12) == 0;
}

/* Apple NVRAM escaping: run of n (1..127) 0x00 or 0xff bytes => 0xff, n|bit7 */
static size_t apple_nvram_unescape(const u8 *in, size_t n, u8 *to, size_t cap)
{
	size_t i, o = 0;

	for (i = 0; i < n; i++) {
		size_t run = 1;
		u8 v = in[i];

		if (v == 0xffU) {
			if (++i == n)
				return 0;
			run = in[i] & 0x7fU;
			if (!run)
				return 0;
			v = (in[i] & 0x80U) ? 0xffU : 0x00U;
		}
		if (run > cap - o)
			return 0;
		memset(to + o, v, run);
		o += run;
	}
	return o;
}

static size_t apple_nvram_escape(const u8 *in, size_t n, u8 *to, size_t cap)
{
	size_t i, o = 0, run;

	for (i = 0; i < n; i += run) {
		run = 1;
		if (in[i] != 0x00U && in[i] != 0xffU) {
			if (o >= cap)
				return 0;
			to[o++] = in[i];
			continue;
		}
		while (i + run < n && in[i + run] == in[i] && run < 0x7fU)
			run++;
		if (cap - o < 2)
			return 0;
		to[o++] = 0xffU;
		to[o++] = (u8)(run | (in[i] & 0x80U));
	}
	return o;
}

/* Strict canonical X.690 DER element reader. */
static const u8 *apple_art_der_elem(const u8 **p, const u8 *end, u8 tag,
				    size_t *len)
{
	const u8 *q = *p;
	size_t n;

	if (end - q < 2 || q[0] != tag)
		return NULL;
	n = q[1];
	q += 2;
	if (n == 0x81U) {
		if (end - q < 1 || q[0] < 0x80U)
			return NULL;
		n = q[0];
		q += 1;
	} else if (n == 0x82U) {
		if (end - q < 2 || q[0] == 0)
			return NULL;
		n = ((size_t)q[0] << 8) | q[1];
		q += 2;
	} else if (n >= 0x80U) {
		return NULL;
	}
	if ((size_t)(end - q) < n)
		return NULL;
	*len = n;
	*p = q + n;
	return q;
}

/* Canonical X.690 non-negative integer fitting in u64. */
static bool apple_art_der_uint64(const u8 *v, size_t n, u64 *out)
{
	u64 val = 0;
	size_t i;

	if (n == 0 || n > 9)
		return false;
	if (v[0] & 0x80U)
		return false;
	if (n > 1 && v[0] == 0x00U && !(v[1] & 0x80U))
		return false;
	if (n == 9 && v[0] != 0x00U)
		return false;
	for (i = 0; i < n; i++)
		val = (val << 8) | v[i];
	*out = val;
	return true;
}

/*
 * SEQ {
 *   INT 0,
 *   SEQ { INT counter, OCTETS ticket_hash(20), OCTETS, OCTETS, SET { ... } },
 *   OCTETS mac(32)
 * }
 */
static int apple_art_parse(const u8 *der, size_t len,
			   struct apple_art_parsed *out)
{
	const u8 *p = der, *end = der + len, *inner, *inner_end, *v;
	const u8 *sp, *send;
	u32 seen[8] = { };
	size_t n, set_items = 0;

	memset(out, 0, sizeof(*out));
	if (!der || len < 64 || len > APPLE_NVRAM_ART_MAX)
		return -EBADMSG;

	v = apple_art_der_elem(&p, end, 0x30U, &n);
	if (!v || p != end)
		return -EBADMSG;

	p = v;
	v = apple_art_der_elem(&p, end, 0x02U, &n);
	if (!v || n != 1 || v[0] != 0)
		return -EBADMSG;

	inner = apple_art_der_elem(&p, end, 0x30U, &n);
	if (!inner)
		return -EBADMSG;
	inner_end = p;

	v = apple_art_der_elem(&p, end, 0x04U, &n);
	if (!v || n != 32 || p != end)
		return -EBADMSG;

	p = inner;
	v = apple_art_der_elem(&p, inner_end, 0x02U, &n);
	if (!v || !apple_art_der_uint64(v, n, &out->counter))
		return -EBADMSG;

	v = apple_art_der_elem(&p, inner_end, 0x04U, &n);
	if (!v || n != 20)
		return -EBADMSG;
	out->hash_off = (size_t)(v - der);

	if (!apple_art_der_elem(&p, inner_end, 0x04U, &n) ||
	    !apple_art_der_elem(&p, inner_end, 0x04U, &n))
		return -EBADMSG;
	out->head_end = (size_t)(p - der);

	v = apple_art_der_elem(&p, inner_end, 0x31U, &n);
	if (!v || p != inner_end || n == 0)
		return -EBADMSG;
	out->set_off = (size_t)(v - der);
	out->set_len = n;

	sp = v;
	send = v + n;
	{
		int prev_tag = -1;

		while (sp < send) {
			u8 tag = *sp;
			const u8 *sv;
			u64 dummy = 0;

			/* Reject multi-byte DER tags and require strictly ascending SET order. */
			if ((tag & 0x1fU) == 0x1fU || (int)tag <= prev_tag)
				return -EBADMSG;
			sv = apple_art_der_elem(&sp, send, tag, &n);
			if (!sv)
				return -EBADMSG;
			if (seen[tag >> 5] & (1U << (tag & 31U)))
				return -EBADMSG;
			/* Known counter fields c0..c3 must be canonical DER non-negative ints. */
			if (tag >= 0xc0U && tag <= 0xc3U &&
			    !apple_art_der_uint64(sv, n, &dummy))
				return -EBADMSG;
			seen[tag >> 5] |= 1U << (tag & 31U);
			prev_tag = (int)tag;
			set_items++;
		}
	}
	if (!set_items)
		return -EBADMSG;

	out->len = len;
	return 0;
}

static int apple_nvram_parse_raw(const u8 raw[APPLE_NVRAM_SIZE],
				 struct apple_nvram_parsed *out)
{
	const u8 *d = raw, *end = d + APPLE_NVRAM_FREE_OFF;
	const u8 *p = d + APPLE_NVRAM_VARS_OFF, *z;
	u32 gen;
	int found = 0;

	memset(out, 0, sizeof(*out));
	if (!apple_nvram_header_ok(d, 0x5aU, 0x20U, "nvram\0\0\0\0\0\0\0") ||
	    !apple_nvram_header_ok(d + 0x20U, 0x71U,
				   APPLE_NVRAM_FREE_OFF - 0x20U,
				   "common\0\0\0\0\0\0") ||
	    !apple_nvram_header_ok(d + APPLE_NVRAM_FREE_OFF, 0x7fU,
				   APPLE_NVRAM_SIZE - APPLE_NVRAM_FREE_OFF,
				   "wwwwwwwwwwww"))
		return -EINVAL;

	if (get_unaligned_le32(d + 16) !=
	    apple_nvram_adler32(d + 20, APPLE_NVRAM_SIZE - 20))
		return -EBADMSG;

	gen = get_unaligned_le32(d + 20);
	if (!gen ||
	    !apple_nvram_mem_is_zero(d + 24, d + 32) ||
	    !apple_nvram_mem_is_zero(d + APPLE_NVRAM_FREE_OFF + 16,
				     d + APPLE_NVRAM_SIZE))
		return -EINVAL;

	while (p < end && *p) {
		z = memchr(p, 0, (size_t)(end - p));
		if (!z)
			return -EINVAL;
		if ((size_t)(z - p) >= APPLE_NVRAM_ART_KEY_LEN &&
		    memcmp(p, APPLE_NVRAM_ART_KEY,
			   APPLE_NVRAM_ART_KEY_LEN) == 0) {
			out->art_pos = (size_t)((p + APPLE_NVRAM_ART_KEY_LEN) - d);
			out->art_len = (size_t)((z - d) - out->art_pos);
			found++;
		}
		p = z + 1;
	}
	out->vars_end = (size_t)(p - d);
	if (p == end || !apple_nvram_mem_is_zero(p, end))
		return -EINVAL;
	if (found != 1 || out->art_len == 0)
		return -ENOENT;

	out->generation = gen;
	out->tok.len = apple_nvram_unescape(d + out->art_pos, out->art_len,
					    out->tok_der,
					    sizeof(out->tok_der));
	if (!out->tok.len)
		return -EBADMSG;

	return apple_art_parse(out->tok_der, out->tok.len, &out->tok);
}

static int apple_nvram_build_image(const u8 live_raw[APPLE_NVRAM_SIZE],
				   const struct apple_nvram_parsed *live,
				   const u8 *new_der, size_t new_der_len,
				   u32 bump, u8 out_raw[APPLE_NVRAM_SIZE],
				   u8 *esc_buf, size_t esc_cap,
				   struct apple_nvram_parsed *verify_out)
{
	size_t esc_len, tail;
	u32 new_gen;
	int ret;

	if (!new_der || new_der_len == 0 || new_der_len > APPLE_NVRAM_ART_MAX)
		return -EINVAL;
	if (!esc_buf || esc_cap < 2 * APPLE_NVRAM_ART_MAX)
		return -EINVAL;
	if (bump && live->generation > U32_MAX - bump)
		return -EOVERFLOW;

	esc_len = apple_nvram_escape(new_der, new_der_len, esc_buf, esc_cap);
	if (!esc_len)
		return -ENOSPC;

	tail = live->vars_end - (live->art_pos + live->art_len);
	/* Strictly '<' guarantees at least one terminating NUL before FREE. */
	if (live->art_pos + esc_len + tail >= APPLE_NVRAM_FREE_OFF)
		return -ENOSPC;

	memcpy(out_raw, live_raw, APPLE_NVRAM_SIZE);
	memset(out_raw + live->art_pos, 0,
	       APPLE_NVRAM_FREE_OFF - live->art_pos);
	memcpy(out_raw + live->art_pos, esc_buf, esc_len);
	memcpy(out_raw + live->art_pos + esc_len,
	       live_raw + live->art_pos + live->art_len, tail);

	new_gen = live->generation + bump;
	put_unaligned_le32(new_gen, out_raw + 20);
	put_unaligned_le32(apple_nvram_adler32(out_raw + 20,
					       APPLE_NVRAM_SIZE - 20),
			   out_raw + 16);

	ret = apple_nvram_parse_raw(out_raw, verify_out);
	if (ret)
		return ret;
	if (verify_out->tok.len != new_der_len ||
	    memcmp(verify_out->tok_der, new_der, new_der_len) != 0)
		return -EBADMSG;
	return 0;
}

/*
 * Parse live 8 KiB NVRAM image and require exact canonical re-encoding
 * identity before trusting it for any modification.
 */
static int apple_nvram_parse_and_verify(const u8 raw[APPLE_NVRAM_SIZE],
					struct apple_nvram_parsed *out,
					u8 scratch[APPLE_NVRAM_SIZE],
					u8 *esc_buf, size_t esc_cap,
					struct apple_nvram_parsed *check)
{
	int ret;

	ret = apple_nvram_parse_raw(raw, out);
	if (ret)
		return ret;
	ret = apple_nvram_build_image(raw, out, out->tok_der, out->tok.len, 0,
				      scratch, esc_buf, esc_cap, check);
	if (ret)
		return ret;
	if (memcmp(raw, scratch, APPLE_NVRAM_SIZE) != 0)
		return -EBADMSG;
	return 0;
}

static bool apple_nvram_has_headroom(const struct apple_nvram_parsed *live,
				     size_t min_free)
{
	if (!live || live->generation > U32_MAX - 16U)
		return false;
	if (live->vars_end >= APPLE_NVRAM_FREE_OFF)
		return false;
	return (APPLE_NVRAM_FREE_OFF - live->vars_end) >= min_free;
}

/*
 * Enforce dual-boot ART transition policy between live NVRAM token and
 * incoming SEP SAVE candidate. Populates full moved_mask across the entire
 * subcounter SET even when rejecting so logs pinpoint which tag caused refusal.
 *
 * Requires exact +1 main-counter advance, at least one moved subcounter, and
 * exact +1 advances restricted strictly to tags in allow_mask (plus idempotent
 * byte-identical retries).
 */
static int apple_art_compare_policy(const struct apple_art_parsed *live,
				    const u8 *live_der,
				    const struct apple_art_parsed *cand,
				    const u8 *cand_der,
				    u32 allow_mask,
				    struct apple_nvram_art_info *info)
{
	const u8 *a, *b, *a_end, *b_end;
	size_t fixed_len;
	bool refused = false;

	info->old_counter = live->counter;
	info->new_counter = cand->counter;
	info->moved_mask = 0;
	info->unchanged = false;
	info->non_subcounter_changed = false;

	/* Boot ticket SHA-1 must match exactly. */
	if (memcmp(live_der + live->hash_off, cand_der + cand->hash_off, 20) != 0) {
		info->non_subcounter_changed = true;
		return -EPERM;
	}

	/* Fixed prefix (ticket hash + opaque blobs before SET) must not change. */
	fixed_len = live->head_end - live->hash_off;
	if (cand->head_end - cand->hash_off != fixed_len ||
	    memcmp(live_der + live->hash_off, cand_der + cand->hash_off,
		   fixed_len) != 0) {
		info->non_subcounter_changed = true;
		return -EPERM;
	}

	/* Byte-identical token (idempotent retry): allowed without advancing. */
	if (live->len == cand->len &&
	    memcmp(live_der, cand_der, live->len) == 0) {
		info->unchanged = true;
		return 0;
	}

	if (cand->counter <= live->counter)
		return -ESTALE;
	if (live->counter == U64_MAX || cand->counter != live->counter + 1U)
		refused = true;

	a = live_der + live->set_off;
	a_end = a + live->set_len;
	b = cand_der + cand->set_off;
	b_end = b + cand->set_len;

	while (a < a_end && b < b_end) {
		const u8 *x, *y;
		size_t n = 0, m = 0;
		u8 tag_a = *a, tag_b = *b;

		if (tag_a != tag_b) {
			info->non_subcounter_changed = true;
			return -EPERM;
		}
		x = apple_art_der_elem(&a, a_end, tag_a, &n);
		y = apple_art_der_elem(&b, b_end, tag_b, &m);
		if (!x || !y)
			return -EBADMSG;
		if (n == m && memcmp(x, y, n) == 0)
			continue;

		if (tag_a >= 0xc0U && tag_a <= 0xc3U) {
			u32 bit = 1U << (tag_a - 0xc0U);
			u64 from = 0, to = 0;

			info->moved_mask |= bit;
			if (!apple_art_der_uint64(x, n, &from) ||
			    !apple_art_der_uint64(y, m, &to)) {
				refused = true;
				continue;
			}
			if (from == U64_MAX || to <= from ||
			    to != from + 1U || !(allow_mask & bit))
				refused = true;
		} else {
			if (tag_a >= 0xc0U && tag_a <= 0xdfU)
				info->moved_mask |= 1U << (tag_a - 0xc0U);
			info->non_subcounter_changed = true;
			refused = true;
		}
	}

	if (a != a_end || b != b_end) {
		info->non_subcounter_changed = true;
		return -EPERM;
	}

	if (!info->moved_mask)
		refused = true;

	return refused ? -EPERM : 0;
}

/* <<< APPLE_NVRAM_ART_CORE_END */

#endif /* _APPLE_ASP_NVRAM_ART_H */
