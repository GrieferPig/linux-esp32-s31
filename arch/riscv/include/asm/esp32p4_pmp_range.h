/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ESP32-P4 Shared Dynamic PMP Range Coalescing & Slot Management
 *
 * Self-contained header shared by the kernel MMU backend (arch/riscv/mm/esp32p4_mmu.c)
 * and the host-side property/fuzz test harness (tools/testing/esp32p4_pmp/).
 * Uses zero dynamic allocations.
 */
#ifndef _ASM_RISCV_ESP32P4_PMP_RANGE_H
#define _ASM_RISCV_ESP32P4_PMP_RANGE_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/bitops.h>
#include <linux/string.h>
#else
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t s32;
#endif

/*
 * ESP32-P4 TRM v1.0, Chapter 2 Section 2.10.1 (Standard PMP):
 * - pmpXcfg bits: R(0), W(1), X(2), A(4:3), XL(6), L(7).
 * - Minimum NAPOT granule: 128 bytes; NA4 unsupported.
 * - Up to 16 implemented PMP CSR pairs (pmpaddr0..15, pmpcfg0..3).
 */
#define P4_PMP_R		0x01U
#define P4_PMP_W		0x02U
#define P4_PMP_X		0x04U
#define P4_PMP_PERM_MASK	0x07U
#define P4_PMP_A_OFF		0x00U
#define P4_PMP_A_TOR		0x08U
#define P4_PMP_A_NAPOT		0x18U
#define P4_PMP_A_MASK		0x18U
#define P4_PMP_XL		0x40U
#define P4_PMP_L		0x80U

#define P4_PMP_LEGACY_SLOTS	16U
#define P4_PMP_SLOTS		32U
#define P4_PMP_CFG_WORDS	(P4_PMP_SLOTS / 4U)
#define P4_PMP_DYN_MAX		P4_PMP_SLOTS
#define P4_PMP_GRANULE		128U

#define P4_PMP_MAX_SLOTS_CAP	832U
#define P4_PMP_WORDS		((P4_PMP_MAX_SLOTS_CAP + 31U) / 32U)
#define P4_PMP_MAX_ORDER	8U  /* largest aligned range in 0x48800000..0x4bbfffff */

/* Present and R/W/X planes, including absent bits for kernel VA holes. */
struct p4_pmp_perm_map {
	u32 present[P4_PMP_WORDS];
	u32 perm_r[P4_PMP_WORDS];
	u32 perm_w[P4_PMP_WORDS];
	u32 perm_x[P4_PMP_WORDS];
};

struct p4_pmp_range {
	u32 start_slot;
	u32 nr_slots;
	u32 base;
	u32 size;
	u8 order;
	u8 perms;
};

enum p4_pmp_evict_policy {
	P4_PMP_EVICT_RR = 0,
	P4_PMP_EVICT_LRU = 1,
	P4_PMP_EVICT_SIZE_LRU = 2,
	P4_PMP_EVICT_COST_AGE = 3,
	P4_PMP_EVICT_EXEC_LRU = 4,
	P4_PMP_EVICT_RANDOM = 5,
	P4_PMP_EVICT_NR = 6,
};

struct p4_pmp_table_state {
	u32 valid_bm;
	u32 nr_slots;
	u32 used;
	u32 cursor;
	u32 epoch;
	u32 random_state;
	u32 base[P4_PMP_DYN_MAX];
	u32 size[P4_PMP_DYN_MAX];
	u32 last_epoch[P4_PMP_DYN_MAX];
	u8 perms[P4_PMP_DYN_MAX];
	u8 order[P4_PMP_DYN_MAX];
};

struct p4_pmp_install_plan {
	u32 target_idx;
	u32 clear_mask;
	u32 freed_slots;
	u32 evicted_pages;
	u32 evicted_base;
	bool already_exact;
	bool consolidated;
	bool evicted;
};

static inline u32 p4_pmp_napot_addr(u32 base, u32 size)
{
	return (base >> 2) | ((size >> 3) - 1U);
}

static inline void p4_pmp_perm_map_zero(struct p4_pmp_perm_map *map)
{
	memset(map, 0, sizeof(*map));
}

static inline void p4_pmp_perm_map_set(struct p4_pmp_perm_map *map,
				       u32 uslot, bool present, u8 perms)
{
	u32 w = uslot >> 5;
	u32 bit = 1U << (uslot & 31U);

	if (present) {
		map->present[w] |= bit;
		if (perms & P4_PMP_R)
			map->perm_r[w] |= bit;
		else
			map->perm_r[w] &= ~bit;
		if (perms & P4_PMP_W)
			map->perm_w[w] |= bit;
		else
			map->perm_w[w] &= ~bit;
		if (perms & P4_PMP_X)
			map->perm_x[w] |= bit;
		else
			map->perm_x[w] &= ~bit;
	} else {
		map->present[w] &= ~bit;
		map->perm_r[w] &= ~bit;
		map->perm_w[w] &= ~bit;
		map->perm_x[w] &= ~bit;
	}
}

static inline bool p4_pmp_perm_map_test(const struct p4_pmp_perm_map *map, u32 uslot)
{
	return (map->present[uslot >> 5] & (1U << (uslot & 31U))) != 0U;
}

static inline u8 p4_pmp_perm_map_get(const struct p4_pmp_perm_map *map, u32 uslot)
{
	u32 w = uslot >> 5;
	u32 bit = 1U << (uslot & 31U);
	u8 p;

	if (!(map->present[w] & bit))
		return 0;

	p = ((map->perm_r[w] & bit) ? P4_PMP_R : 0U) |
	    ((map->perm_w[w] & bit) ? P4_PMP_W : 0U) |
	    ((map->perm_x[w] & bit) ? P4_PMP_X : 0U);
	return p;
}

static inline u32 p4_pmp_match_word(const struct p4_pmp_perm_map *map, u32 w,
				    u32 pr, u32 pw, u32 px)
{
	return map->present[w] &
	       ~(map->perm_r[w] ^ pr) &
	       ~(map->perm_w[w] ^ pw) &
	       ~(map->perm_x[w] ^ px);
}

static inline bool p4_pmp_buddy_match_words(const struct p4_pmp_perm_map *map,
					    u32 start, u32 len,
					    u32 pr, u32 pw, u32 px)
{
	u32 end = start + len;
	u32 w = start >> 5;
	u32 ew = (end - 1U) >> 5;
	u32 sbit = start & 31U;
	u32 ebit = end & 31U;
	u32 smask = ~0U << sbit;
	u32 emask = ebit ? ((1U << ebit) - 1U) : ~0U;

	if (w == ew) {
		u32 mask = smask & emask;

		return (p4_pmp_match_word(map, w, pr, pw, px) & mask) == mask;
	}

	if ((p4_pmp_match_word(map, w, pr, pw, px) & smask) != smask)
		return false;

	for (w++; w < ew; w++) {
		if (p4_pmp_match_word(map, w, pr, pw, px) != ~0U)
			return false;
	}

	return (p4_pmp_match_word(map, ew, pr, pw, px) & emask) == emask;
}

/*
 * Find the largest naturally aligned (absolute-VA NAPOT) block containing
 * @uslot whose slots all lie within [0, @aperture_slots) and share exact @perms.
 * Both @aperture_start and @aperture_slots bounds are strictly enforced.
 */
static inline bool p4_pmp_select_range(const struct p4_pmp_perm_map *map,
				       u32 aperture_start, u32 aperture_slots,
				       u32 page_shift, u32 uslot,
				       struct p4_pmp_range *out)
{
	u32 abs_base, abs_u, pr, pw, px, start_slot, nr_slots;
	u8 perms, order = 0, k;

	if (!map || !out || uslot >= aperture_slots ||
	    aperture_slots > (P4_PMP_WORDS * 32U))
		return false;

	perms = p4_pmp_perm_map_get(map, uslot);
	if (!perms)
		return false;

	abs_base = aperture_start >> page_shift;
	abs_u = abs_base + uslot;
	pr = (perms & P4_PMP_R) ? ~0U : 0U;
	pw = (perms & P4_PMP_W) ? ~0U : 0U;
	px = (perms & P4_PMP_X) ? ~0U : 0U;

	if (((abs_base & 31U) == 0U) && ((aperture_slots & 31U) == 0U)) {
		u32 w = uslot >> 5;
		u32 bit = uslot & 31U;
		u32 m = p4_pmp_match_word(map, w, pr, pw, px);

		if (m == ~0U) {
			order = 5U;
		} else {
			for (k = 0; k < 5U; k++) {
				u32 len = 1U << k;
				u32 buddy_bit = (bit & ~(len - 1U)) ^ len;
				u32 bmask = (len == 16U) ?
					    (0xFFFFU << buddy_bit) :
					    (((1U << len) - 1U) << buddy_bit);

				if ((m & bmask) != bmask)
					break;
				order = (u8)(k + 1U);
			}
		}

		if (order == 5U) {
			for (k = 5U; k < P4_PMP_MAX_ORDER; k++) {
				u32 cur_len = 1U << k;
				u32 next_len = cur_len << 1;
				u32 abs_next_start = abs_u & ~(next_len - 1U);
				u32 next_start, buddy_start, bw, bw_cnt, j;

				if (abs_next_start < abs_base)
					break;
				next_start = abs_next_start - abs_base;
				if (next_start >= aperture_slots ||
				    next_len > aperture_slots - next_start)
					break;

				buddy_start = next_start +
					      ((abs_u & cur_len) ? 0U : cur_len);
				bw = buddy_start >> 5;
				bw_cnt = cur_len >> 5;
				for (j = 0; j < bw_cnt; j++) {
					if (p4_pmp_match_word(map, bw + j,
							      pr, pw, px) != ~0U)
						goto done;
				}
				order = (u8)(k + 1U);
			}
		}
	} else {
		for (k = 0; k < P4_PMP_MAX_ORDER; k++) {
			u32 cur_len = 1U << k;
			u32 next_len = cur_len << 1;
			u32 abs_next_start = abs_u & ~(next_len - 1U);
			u32 next_start, buddy_start;

			if (abs_next_start < abs_base)
				break;
			next_start = abs_next_start - abs_base;
			if (next_start >= aperture_slots ||
			    next_len > aperture_slots - next_start)
				break;

			buddy_start = next_start +
				      ((abs_u & cur_len) ? 0U : cur_len);
			if (!p4_pmp_buddy_match_words(map, buddy_start, cur_len,
						      pr, pw, px))
				break;
			order = (u8)(k + 1U);
		}
	}

done:
	nr_slots = 1U << order;
	start_slot = (abs_u & ~(nr_slots - 1U)) - abs_base;
	out->start_slot = start_slot;
	out->nr_slots = nr_slots;
	out->base = aperture_start + (start_slot << page_shift);
	out->size = nr_slots << page_shift;
	out->order = order;
	out->perms = perms;
	return true;
}

static inline void p4_pmp_table_reset(struct p4_pmp_table_state *t, u32 nr_slots)
{
	u32 save_nr = nr_slots;

	if (save_nr > P4_PMP_DYN_MAX)
		save_nr = P4_PMP_DYN_MAX;
	memset(t, 0, sizeof(*t));
	t->nr_slots = save_nr;
	t->random_state = 1U;
}

static inline u32 p4_pmp_ctz32(u32 v)
{
#ifdef __KERNEL__
	return (u32)__ffs(v);
#else
	return (u32)__builtin_ctz(v);
#endif
}

static inline bool p4_pmp_ranges_overlap(u32 a_base, u32 a_size,
					 u32 b_base, u32 b_size)
{
	u32 a_last = a_base + (a_size - 1U);
	u32 b_last = b_base + (b_size - 1U);

	return !(a_last < b_base || b_last < a_base);
}

static inline bool p4_pmp_addr_in_range(u32 addr, u32 base, u32 size)
{
	return addr >= base && (u32)(addr - base) < size;
}

/* Xorshift32 has 2^32 - 1 nonzero states. Reject the excess before
 * taking a residue so every legal victim has the same probability.
 */
static inline u32 p4_pmp_pick_random(struct p4_pmp_table_state *t, u32 mask,
                                      u32 count)
{
	u32 limit = 0xffffffffU - (0xffffffffU % count);
	u32 state = t->random_state ? t->random_state : 1U;
	u32 rank;

	do {
		state ^= state << 13;
		state ^= state >> 17;
		state ^= state << 5;
	} while (state - 1U >= limit);
	t->random_state = state;
	rank = (state - 1U) % count;
	while (rank--)
		mask &= mask - 1U;
	return p4_pmp_ctz32(mask);
}

static inline bool p4_pmp_plan_install(struct p4_pmp_table_state *t,
				       const struct p4_pmp_range *range,
				       u32 keep_pc, u32 keep_sp,
				       enum p4_pmp_evict_policy policy,
				       u32 page_shift,
				       struct p4_pmp_install_plan *plan)
{
	u32 nr = t->nr_slots;
	u32 all_mask, valid_bm, free_bm;
	u32 r_base, r_size, r_last;
	u32 overlap_bm = 0, target = 0;
	u32 random_bm = 0, random_nr = 0;
	u32 now, best_idx = 0;
	bool found_victim = false;

	plan->clear_mask = 0;
	plan->freed_slots = 0;
	plan->evicted_pages = 0;
	plan->evicted_base = 0;
	plan->already_exact = false;
	plan->consolidated = false;
	plan->evicted = false;

	if (!nr || nr > P4_PMP_DYN_MAX || !range->perms || !range->size)
		return false;

	all_mask = ~0U >> (32U - nr);
	valid_bm = t->valid_bm & all_mask;
	free_bm = all_mask & ~valid_bm;
	r_base = range->base;
	r_size = range->size;
	r_last = r_base + (r_size - 1U);
	now = t->epoch;

	if (!free_bm && policy != P4_PMP_EVICT_RR) {
		/* Common refill steady state: fuse overlap check & victim scan */
		if (policy == P4_PMP_EVICT_SIZE_LRU) {
			u8 best_order = 0xFFU;
			u32 best_age = 0;
			u32 i;

			for (i = 0; i < nr; i++) {
				u32 cb = t->base[i];
				u32 cs = t->size[i];

				if (!(cb + (cs - 1U) < r_base || r_last < cb))
					overlap_bm |= (1U << i);
				if (p4_pmp_addr_in_range(keep_pc, cb, cs) ||
				    p4_pmp_addr_in_range(keep_sp, cb, cs))
					continue;
				if (!found_victim || t->order[i] < best_order ||
				    (t->order[i] == best_order &&
				     (u32)(now - t->last_epoch[i]) > best_age)) {
					best_order = t->order[i];
					best_age = now - t->last_epoch[i];
					best_idx = i;
					found_victim = true;
				}
			}
		} else if (policy == P4_PMP_EVICT_LRU ||
			   policy == P4_PMP_EVICT_EXEC_LRU) {
			bool exec_lru = policy == P4_PMP_EVICT_EXEC_LRU;
			u32 best_age = 0;
			u32 i;

			for (i = 0; i < nr; i++) {
				u32 cb = t->base[i];
				u32 cs = t->size[i];
				bool at_pc = p4_pmp_addr_in_range(keep_pc, cb, cs);
				bool executable = t->perms[i] & P4_PMP_X;
				u32 age;

				if (!(cb + (cs - 1U) < r_base || r_last < cb))
					overlap_bm |= (1U << i);
				/*
				 * The saved PC at a refill is a sample of user
				 * execution. PMP hits cannot update recency directly.
				 */
				if (exec_lru && at_pc && executable)
					t->last_epoch[i] = now;
				if (at_pc || p4_pmp_addr_in_range(keep_sp, cb, cs))
					continue;
				age = now - t->last_epoch[i];
				/* Favor executable grants for one table's worth of refills. */
				if (exec_lru && executable)
					age -= age < nr ? age : nr;
				if (!found_victim || age > best_age) {
					best_age = age;
					best_idx = i;
					found_victim = true;
				}
			}
		} else if (policy == P4_PMP_EVICT_RANDOM) {
			u32 i;

			for (i = 0; i < nr; i++) {
				u32 cb = t->base[i];
				u32 cs = t->size[i];

				if (!(cb + (cs - 1U) < r_base || r_last < cb))
					overlap_bm |= 1U << i;
				if (p4_pmp_addr_in_range(keep_pc, cb, cs) ||
				    p4_pmp_addr_in_range(keep_sp, cb, cs))
					continue;
				random_bm |= 1U << i;
				random_nr++;
			}
		} else {
			/* P4_PMP_EVICT_COST_AGE */
			s32 best_score = (s32)0x80000000;
			u32 i;

			for (i = 0; i < nr; i++) {
				u32 cb = t->base[i];
				u32 cs = t->size[i];
				u32 age;
				s32 score;

				if (!(cb + (cs - 1U) < r_base || r_last < cb))
					overlap_bm |= (1U << i);
				if (p4_pmp_addr_in_range(keep_pc, cb, cs) ||
				    p4_pmp_addr_in_range(keep_sp, cb, cs))
					continue;
				age = now - t->last_epoch[i];
				if (age > 0x3FFFFFFFU)
					age = 0x3FFFFFFFU;
				score = (s32)age - (s32)((u32)t->order[i] << 2);
				if (!found_victim || score > best_score) {
					best_score = score;
					best_idx = i;
					found_victim = true;
				}
			}
		}
		if (!found_victim) {
			u32 cur = t->cursor;

			best_idx = (cur < nr) ? cur : 0U;
		}
	} else {
		u32 scan_bm = valid_bm;

		while (scan_bm) {
			u32 i = p4_pmp_ctz32(scan_bm);
			u32 cb = t->base[i];
			u32 cs = t->size[i];

			scan_bm &= ~(1U << i);
			if (!(cb + (cs - 1U) < r_base || r_last < cb))
				overlap_bm |= (1U << i);
		}
	}

	if (overlap_bm) {
		target = p4_pmp_ctz32(overlap_bm);
		overlap_bm &= ~(1U << target);
		if (!overlap_bm &&
		    t->base[target] == r_base &&
		    t->size[target] == r_size &&
		    t->perms[target] == range->perms) {
			t->last_epoch[target] = now;
			t->epoch = now + 1U;
			plan->target_idx = target;
			plan->already_exact = true;
			return true;
		}
		plan->target_idx = target;
		plan->clear_mask = overlap_bm;
		plan->consolidated = true;
		while (overlap_bm) {
			u32 extra = p4_pmp_ctz32(overlap_bm);

			overlap_bm &= ~(1U << extra);
			t->valid_bm &= ~(1U << extra);
			t->base[extra] = 0;
			t->size[extra] = 0;
			t->perms[extra] = 0;
			t->order[extra] = 0;
			t->used--;
			plan->freed_slots++;
		}
	} else if (free_bm) {
		target = p4_pmp_ctz32(free_bm);
		t->valid_bm |= (1U << target);
		t->used++;
		plan->target_idx = target;
	} else {
		if (policy == P4_PMP_EVICT_RR) {
			u32 start = (t->cursor < nr) ? t->cursor : 0U;
			u32 cand = start;

			best_idx = start;
			do {
				if ((valid_bm & (1U << cand)) &&
				    !p4_pmp_addr_in_range(keep_pc, t->base[cand], t->size[cand]) &&
				    !p4_pmp_addr_in_range(keep_sp, t->base[cand], t->size[cand])) {
					best_idx = cand;
					break;
				}
				if (++cand >= nr)
					cand = 0U;
			} while (cand != start);
		}
		if (policy == P4_PMP_EVICT_RANDOM) {
			if (!random_nr)
				return false;
			best_idx = p4_pmp_pick_random(t, random_bm, random_nr);
		}
		target = best_idx;
		{
			u32 next_cur = target + 1U;

			t->cursor = (next_cur >= nr) ? 0U : next_cur;
		}
		plan->evicted = true;
		plan->evicted_pages = t->size[target] >> page_shift;
		plan->evicted_base = t->base[target];
		plan->target_idx = target;
	}

	t->base[target] = r_base;
	t->size[target] = r_size;
	t->perms[target] = range->perms;
	t->order[target] = range->order;
	t->last_epoch[target] = now;
	t->epoch = now + 1U;
	return true;
}

#endif /* _ASM_RISCV_ESP32P4_PMP_RANGE_H */
