// SPDX-License-Identifier: GPL-2.0-only
/*
 * Host-side property, exhaustive, randomized, and hardware-PMP-model fuzz test
 * for ESP32-P4 dynamic PMP range coalescing (esp32p4_pmp_range.h).
 *
 * Build & run:
 *   gcc -O2 -Wall -Wextra -Werror -fsanitize=address,undefined \
 *       -I../../../arch/riscv/include/asm test_pmp_coalesce.c -o /tmp/test_pmp_coalesce
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>

#include "../../../arch/riscv/include/asm/esp32p4_pmp_range.h"

#define APERTURE_START 0x4a000000U
#define APERTURE_SLOTS 448U
#define PAGE_SHIFT_16  16U
#define PAGE_SIZE_16   (1U << PAGE_SHIFT_16)

/* Fast splitmix64 PRNG for deterministic reproducible fuzzing */
static uint64_t rng_state = 0x123456789abcdef0ULL;

static inline uint32_t next_u32(void)
{
	uint64_t z = (rng_state += 0x9e3779b97f4a7c15ULL);

	z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
	z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
	return (uint32_t)((z ^ (z >> 31)) & 0xffffffffU);
}

struct ref_ctx {
	bool present[P4_PMP_MAX_SLOTS_CAP];
	uint8_t perms[P4_PMP_MAX_SLOTS_CAP];
	uint16_t phys[P4_PMP_MAX_SLOTS_CAP];
};

static void ctx_zero(struct ref_ctx *rc, struct p4_pmp_perm_map *pmap)
{
	memset(rc, 0, sizeof(*rc));
	p4_pmp_perm_map_zero(pmap);
}

static void ctx_set_slot(struct ref_ctx *rc, struct p4_pmp_perm_map *pmap,
			 uint32_t s, bool pres, uint8_t perms, uint16_t phys)
{
	rc->present[s] = pres;
	rc->perms[s] = pres ? (perms & P4_PMP_PERM_MASK) : 0;
	rc->phys[s] = pres ? phys : 0;
	p4_pmp_perm_map_set(pmap, s, pres && perms != 0, perms);
}

/*
 * Independent brute-force reference oracle for range selection:
 * tries every order from P4_PMP_MAX_ORDER down to 0 linearly.
 */
static bool oracle_select_range(const struct ref_ctx *rc,
				uint32_t aperture_start, uint32_t aperture_slots,
				uint32_t page_shift, uint32_t uslot,
				struct p4_pmp_range *out)
{
	uint32_t abs_base = aperture_start >> page_shift;
	uint32_t abs_u = abs_base + uslot;
	uint8_t perms;

	if (uslot >= aperture_slots || !rc->present[uslot])
		return false;
	perms = rc->perms[uslot];
	if (!perms)
		return false;

	for (int ord = P4_PMP_MAX_ORDER; ord >= 0; ord--) {
		uint32_t len = 1U << ord;
		uint32_t abs_start = abs_u & ~(len - 1U);
		uint32_t start, k;
		bool ok = true;

		if (abs_start < abs_base)
			continue;
		start = abs_start - abs_base;
		if (start >= aperture_slots || len > aperture_slots - start)
			continue;

		for (k = 0; k < len; k++) {
			if (!rc->present[start + k] ||
			    rc->perms[start + k] != perms) {
				ok = false;
				break;
			}
		}
		if (ok) {
			out->start_slot = start;
			out->nr_slots = len;
			out->base = aperture_start + (start << page_shift);
			out->size = len << page_shift;
			out->order = (uint8_t)ord;
			out->perms = perms;
			return true;
		}
	}
	return false;
}

static void verify_select_against_oracle(const struct ref_ctx *rc,
					 const struct p4_pmp_perm_map *pmap,
					 uint32_t ap_start, uint32_t ap_slots,
					 uint32_t uslot, uint32_t *order_hist)
{
	struct p4_pmp_range got, exp;
	bool gok = p4_pmp_select_range(pmap, ap_start, ap_slots, PAGE_SHIFT_16,
				       uslot, &got);
	bool eok = oracle_select_range(rc, ap_start, ap_slots, PAGE_SHIFT_16,
				       uslot, &exp);

	if (gok != eok) {
		fprintf(stderr, "MISMATCH ok: ap_start=%#x slots=%u uslot=%u gok=%d eok=%d\n",
			ap_start, ap_slots, uslot, gok, eok);
		abort();
	}
	if (!gok)
		return;

	if (got.start_slot != exp.start_slot || got.nr_slots != exp.nr_slots ||
	    got.base != exp.base || got.size != exp.size ||
	    got.order != exp.order || got.perms != exp.perms) {
		fprintf(stderr,
			"MISMATCH range ap=%#x/%u slot=%u: got=[%u +%u %#x sz=%#x o=%u p=%u] "
			"exp=[%u +%u %#x sz=%#x o=%u p=%u]\n",
			ap_start, ap_slots, uslot,
			got.start_slot, got.nr_slots, got.base, got.size, got.order, got.perms,
			exp.start_slot, exp.nr_slots, exp.base, exp.size, exp.order, exp.perms);
		abort();
	}

	/* Independent invariant checks on the returned grant */
	assert((got.base & (got.size - 1U)) == 0U);
	assert(got.base >= ap_start);
	assert(got.start_slot + got.nr_slots <= ap_slots);
	assert(uslot >= got.start_slot && uslot < got.start_slot + got.nr_slots);
	for (uint32_t s = got.start_slot; s < got.start_slot + got.nr_slots; s++) {
		assert(rc->present[s]);
		assert(rc->perms[s] == got.perms);
	}
	if (order_hist && got.order <= P4_PMP_MAX_ORDER)
		order_hist[got.order]++;
}

/* Decode NAPOT pmpaddr back into [base, size) */
static void decode_napot(uint32_t pmpaddr, uint32_t *out_base, uint32_t *out_size)
{
	uint32_t t = pmpaddr;
	uint32_t ones = 0;

	while (t & 1U) {
		ones++;
		t >>= 1;
	}
	uint32_t size = 1U << (ones + 3U);
	uint32_t base = (pmpaddr & ~((1U << ones) - 1U)) << 2;

	*out_base = base;
	*out_size = size;
}

/* RISC-V PMP model with 16 or 32 entries, firmware locks and trampoline. */
struct pmp_hw_model {
	uint32_t pmpaddr[P4_PMP_SLOTS];
	uint8_t pmpcfg[P4_PMP_SLOTS];
	uint32_t nr_slots;
	uint32_t static_mask;
	uint8_t dyn_slots[P4_PMP_DYN_MAX];
	uint32_t nr_dyn;
	struct p4_pmp_table_state tbl;
};

#define FW_LOCKED_BASE   0x40000000U
#define FW_LOCKED_SIZE   0x00100000U
#define FW_TOR_START     0x49f00000U
#define FW_TOR_END       0x49f10000U
#define TRAMP_BASE       0x40210000U
#define TRAMP_SIZE       P4_PMP_GRANULE

static void hw_model_init(struct pmp_hw_model *hw, uint32_t nr_slots)
{
	memset(hw, 0, sizeof(*hw));
	hw->nr_slots = nr_slots;
	/* Slot 0: firmware L=1 NAPOT */
	hw->pmpaddr[0] = p4_pmp_napot_addr(FW_LOCKED_BASE, FW_LOCKED_SIZE);
	hw->pmpcfg[0] = P4_PMP_L | P4_PMP_A_NAPOT | P4_PMP_R | P4_PMP_X;
	/* Slots 1 & 2: firmware XL=1 TOR (slot 1 pmpaddr is lower bound!) */
	hw->pmpaddr[1] = FW_TOR_START >> 2;
	hw->pmpcfg[1] = 0;
	hw->pmpaddr[2] = FW_TOR_END >> 2;
	hw->pmpcfg[2] = P4_PMP_XL | P4_PMP_A_TOR | P4_PMP_R;
	/* Slot 3: kernel-installed sigreturn trampoline */
	hw->pmpaddr[3] = p4_pmp_napot_addr(TRAMP_BASE, TRAMP_SIZE);
	hw->pmpcfg[3] = P4_PMP_A_NAPOT | P4_PMP_R | P4_PMP_X;
	hw->static_mask = (1U << 0) | (1U << 1) | (1U << 2) | (1U << 3);
	hw->nr_dyn = 0;
	for (uint32_t i = 4; i < hw->nr_slots; i++)
		hw->dyn_slots[hw->nr_dyn++] = (uint8_t)i;
	p4_pmp_table_reset(&hw->tbl, hw->nr_dyn);
}

static void hw_clear_dyn(struct pmp_hw_model *hw)
{
	for (uint32_t i = 0; i < hw->nr_dyn; i++)
		hw->pmpcfg[hw->dyn_slots[i]] = 0;
	p4_pmp_table_reset(&hw->tbl, hw->nr_dyn);
}

static void hw_apply_range(struct pmp_hw_model *hw, const struct p4_pmp_range *r,
			   uint32_t keep_pc, uint32_t keep_sp,
			   enum p4_pmp_evict_policy policy)
{
	struct p4_pmp_install_plan plan;

	if (!p4_pmp_plan_install(&hw->tbl, r, keep_pc, keep_sp, policy,
				 PAGE_SHIFT_16, &plan))
		return;
	if (plan.already_exact)
		return;

	uint32_t cm = plan.clear_mask;

	while (cm) {
		uint32_t k = p4_pmp_ctz32(cm);

		cm &= ~(1U << k);
		hw->pmpcfg[hw->dyn_slots[k]] = 0;
	}
	uint8_t csr_slot = hw->dyn_slots[plan.target_idx];

	hw->pmpaddr[csr_slot] = p4_pmp_napot_addr(r->base, r->size);
	hw->pmpcfg[csr_slot] = P4_PMP_A_NAPOT | r->perms;
}

static void hw_load_ctx(struct pmp_hw_model *hw, const struct p4_pmp_perm_map *pmap,
			uint32_t hint_slot, uint32_t keep_pc, uint32_t keep_sp,
			enum p4_pmp_evict_policy policy)
{
	struct p4_pmp_range r;
	uint32_t seed_slots[3];
	int nr_seeds = 0;

	hw_clear_dyn(hw);
	if (hint_slot < APERTURE_SLOTS)
		seed_slots[nr_seeds++] = hint_slot;
	if (p4_pmp_addr_in_range(keep_pc, APERTURE_START, APERTURE_SLOTS << PAGE_SHIFT_16))
		seed_slots[nr_seeds++] = (keep_pc - APERTURE_START) >> PAGE_SHIFT_16;
	if (p4_pmp_addr_in_range(keep_sp, APERTURE_START, APERTURE_SLOTS << PAGE_SHIFT_16))
		seed_slots[nr_seeds++] = (keep_sp - APERTURE_START) >> PAGE_SHIFT_16;

	for (int i = 0; i < nr_seeds; i++) {
		if (p4_pmp_select_range(pmap, APERTURE_START, APERTURE_SLOTS,
					PAGE_SHIFT_16, seed_slots[i], &r))
			hw_apply_range(hw, &r, keep_pc, keep_sp, policy);
	}

	uint32_t s = 0;

	while (s < APERTURE_SLOTS && hw->tbl.used < hw->tbl.nr_slots) {
		while (s < APERTURE_SLOTS && !p4_pmp_perm_map_test(pmap, s))
			s++;
		if (s >= APERTURE_SLOTS)
			break;
		if (p4_pmp_select_range(pmap, APERTURE_START, APERTURE_SLOTS,
					PAGE_SHIFT_16, s, &r)) {
			hw_apply_range(hw, &r, keep_pc, keep_sp, policy);
			s = r.start_slot + r.nr_slots;
		} else {
			s++;
		}
	}
}

/* RISC-V lowest-index-wins PMP lookup */
static bool hw_pmp_lookup(const struct pmp_hw_model *hw, uint32_t addr,
			  uint8_t *out_perms, int *out_slot)
{
	for (uint32_t i = 0; i < hw->nr_slots; i++) {
		uint8_t cfg = hw->pmpcfg[i];
		uint8_t mode = cfg & P4_PMP_A_MASK;

		if (mode == P4_PMP_A_OFF)
			continue;
		if (mode == P4_PMP_A_TOR) {
			uint32_t lo = (i == 0) ? 0U : (hw->pmpaddr[i - 1] << 2);
			uint32_t hi = hw->pmpaddr[i] << 2;

			if (addr >= lo && addr < hi) {
				*out_perms = cfg & P4_PMP_PERM_MASK;
				*out_slot = (int)i;
				return true;
			}
		} else if (mode == P4_PMP_A_NAPOT) {
			uint32_t base, size;

			decode_napot(hw->pmpaddr[i], &base, &size);
			if (p4_pmp_addr_in_range(addr, base, size)) {
				*out_perms = cfg & P4_PMP_PERM_MASK;
				*out_slot = (int)i;
				return true;
			}
		}
	}
	*out_perms = 0;
	*out_slot = -1;
	return false;
}

static void verify_hw_model_state(const struct pmp_hw_model *hw,
				  const struct ref_ctx *rc)
{
	/* 1. Static / firmware-locked / trampoline entries untouched */
	assert(hw->pmpaddr[0] == p4_pmp_napot_addr(FW_LOCKED_BASE, FW_LOCKED_SIZE));
	assert(hw->pmpcfg[0] == (P4_PMP_L | P4_PMP_A_NAPOT | P4_PMP_R | P4_PMP_X));
	assert(hw->pmpaddr[1] == (FW_TOR_START >> 2) && hw->pmpcfg[1] == 0);
	assert(hw->pmpaddr[2] == (FW_TOR_END >> 2) &&
	       hw->pmpcfg[2] == (P4_PMP_XL | P4_PMP_A_TOR | P4_PMP_R));
	assert(hw->pmpaddr[3] == p4_pmp_napot_addr(TRAMP_BASE, TRAMP_SIZE));
	assert(hw->pmpcfg[3] == (P4_PMP_A_NAPOT | P4_PMP_R | P4_PMP_X));

	/* 2. Slot accounting and pairwise disjointness of dynamic slots */
	uint32_t pop = 0;

	for (uint32_t i = 0; i < hw->nr_dyn; i++) {
		uint8_t csr = hw->dyn_slots[i];

		if (hw->tbl.valid_bm & (1U << i)) {
			pop++;
			assert((hw->pmpcfg[csr] & P4_PMP_A_MASK) == P4_PMP_A_NAPOT);
			assert((hw->pmpcfg[csr] & P4_PMP_PERM_MASK) == hw->tbl.perms[i]);
			assert(hw->pmpaddr[csr] ==
			       p4_pmp_napot_addr(hw->tbl.base[i], hw->tbl.size[i]));
			assert(hw->tbl.base[i] >= APERTURE_START);
			assert((hw->tbl.base[i] - APERTURE_START) + hw->tbl.size[i] <=
			       (APERTURE_SLOTS << PAGE_SHIFT_16));
			for (uint32_t j = i + 1; j < hw->nr_dyn; j++) {
				if (hw->tbl.valid_bm & (1U << j)) {
					assert(!p4_pmp_ranges_overlap(hw->tbl.base[i],
								      hw->tbl.size[i],
								      hw->tbl.base[j],
								      hw->tbl.size[j]));
				}
			}
		} else {
			assert(hw->pmpcfg[csr] == 0);
		}
	}
	assert(pop == hw->tbl.used);
	assert(hw->tbl.used <= hw->tbl.nr_slots);

	/* 3. Verify every user aperture page against reference ctx */
	uint8_t perms;
	int slot;

	for (uint32_t s = 0; s < APERTURE_SLOTS; s++) {
		uint32_t addr = APERTURE_START + (s << PAGE_SHIFT_16);
		bool hit = hw_pmp_lookup(hw, addr, &perms, &slot);

		if (hit) {
			assert(slot >= 4);
			assert(rc->present[s]);
			assert(perms == rc->perms[s]);
		}
	}

	/* 4. Out-of-aperture probe addresses MUST NOT hit dynamic slots */
	static const uint32_t oob_addrs[] = {
		0x48000000U, 0x49000000U, 0x49ffffffU,
		0x4bc00000U, 0x4bffffffU, 0x50000000U,
	};
	for (size_t k = 0; k < sizeof(oob_addrs) / sizeof(oob_addrs[0]); k++) {
		bool hit = hw_pmp_lookup(hw, oob_addrs[k], &perms, &slot);

		assert(!hit);
	}
	/* Trampoline remains R+X */
	assert(hw_pmp_lookup(hw, TRAMP_BASE, &perms, &slot) &&
	       slot == 3 && perms == (P4_PMP_R | P4_PMP_X));
}

static void test_exhaustive_small(void)
{
	static const uint8_t perm_lut[4] = {
		0,
		P4_PMP_R,
		P4_PMP_R | P4_PMP_W,
		P4_PMP_R | P4_PMP_X,
	};
	static const uint32_t offsets8[] = { 0, 1, 7, 15, 28, 31, 440 };
	static const uint32_t offsets16[] = { 0, 16, 31, 432 };
	struct ref_ctx rc;
	struct p4_pmp_perm_map pmap;
	uint64_t checks = 0;

	/* 1. All 4^8 = 65,536 permission combinations across 7 offsets */
	for (size_t oi = 0; oi < sizeof(offsets8) / sizeof(offsets8[0]); oi++) {
		uint32_t base_s = offsets8[oi];

		ctx_zero(&rc, &pmap);
		for (uint32_t pat = 0; pat < 65536U; pat++) {
			uint32_t tmp = pat;

			for (uint32_t j = 0; j < 8U; j++) {
				uint8_t p = perm_lut[tmp & 3U];

				tmp >>= 2;
				ctx_set_slot(&rc, &pmap, base_s + j, p != 0, p,
					     (uint16_t)(j * 17U));
			}
			for (uint32_t j = 0; j < 8U; j++) {
				verify_select_against_oracle(&rc, &pmap,
							     APERTURE_START,
							     APERTURE_SLOTS,
							     base_s + j, NULL);
				checks++;
			}
		}
	}

	/* 2. All 2^16 = 65,536 presence combinations across 16 slots */
	for (size_t oi = 0; oi < sizeof(offsets16) / sizeof(offsets16[0]); oi++) {
		uint32_t base_s = offsets16[oi];

		ctx_zero(&rc, &pmap);
		for (uint32_t pat = 0; pat < 65536U; pat++) {
			for (uint32_t j = 0; j < 16U; j++) {
				bool pres = (pat & (1U << j)) != 0U;

				ctx_set_slot(&rc, &pmap, base_s + j, pres,
					     P4_PMP_R | P4_PMP_W, (uint16_t)(j * 3U));
			}
			verify_select_against_oracle(&rc, &pmap,
						     APERTURE_START, APERTURE_SLOTS,
						     base_s + (pat & 15U), NULL);
			checks++;
		}
	}

	/* 3. Unaligned aperture fallback path exhaustively over 8 slots */
	ctx_zero(&rc, &pmap);
	for (uint32_t pat = 0; pat < 65536U; pat += 7U) {
		uint32_t tmp = pat;

		for (uint32_t j = 0; j < 8U; j++) {
			uint8_t p = perm_lut[tmp & 3U];

			tmp >>= 2;
			ctx_set_slot(&rc, &pmap, j, p != 0, p, (uint16_t)j);
		}
		verify_select_against_oracle(&rc, &pmap, 0x4a030000U, 111U,
					     pat % 8U, NULL);
		checks++;
	}

	printf("EXHAUSTIVE_SMALL PASS checks=%llu\n", (unsigned long long)checks);
}

static void test_randomized_full_aperture(uint32_t num_cases)
{
	static const uint8_t perm_lut[5] = {
		P4_PMP_R,
		P4_PMP_R | P4_PMP_W,
		P4_PMP_R | P4_PMP_X,
		P4_PMP_R | P4_PMP_W | P4_PMP_X,
		P4_PMP_X,
	};
	struct ref_ctx rc;
	struct p4_pmp_perm_map pmap;
	uint32_t order_hist[P4_PMP_MAX_ORDER + 1] = { 0 };

	for (uint32_t c = 0; c < num_cases; c++) {
		uint32_t ap_start = APERTURE_START;
		uint32_t ap_slots = APERTURE_SLOTS;
		uint32_t query = next_u32() % ap_slots;

		if (c % 256U == 0U) {
			/* Unaligned synthetic aperture coverage too */
			ap_start = APERTURE_START + ((next_u32() % 31U) << PAGE_SHIFT_16);
			ap_slots = 17U + (next_u32() % 400U);
			query = next_u32() % ap_slots;
		}

		if ((c & 7U) == 0U)
			ctx_zero(&rc, &pmap);

		uint32_t mode = next_u32() % 6U;

		if (mode == 0U) {
			/* Large uniform allocation covering up to 256 slots (order 8) */
			uint32_t s0 = next_u32() % (ap_slots / 2U);
			uint32_t len = 1U << (next_u32() % 9U);
			uint8_t perms = perm_lut[next_u32() % 4U];

			if (s0 + len > ap_slots)
				len = ap_slots - s0;
			for (uint32_t k = 0; k < len; k++)
				ctx_set_slot(&rc, &pmap, s0 + k, true, perms,
					     (uint16_t)(next_u32() & 0x1ffU));
			query = s0 + (next_u32() % (len ? len : 1U));
		} else if (mode == 1U) {
			/* Alternating permissions strip */
			uint32_t s0 = next_u32() % ap_slots;
			uint32_t len = 1U + (next_u32() % 32U);

			for (uint32_t k = 0; k < len && s0 + k < ap_slots; k++) {
				uint8_t p = perm_lut[(k + c) % 4U];

				ctx_set_slot(&rc, &pmap, s0 + k, true, p,
					     (uint16_t)((s0 + k) ^ 0xaaU));
			}
			query = s0;
		} else if (mode == 2U) {
			/* Punch sparse holes or single unmapped page */
			uint32_t s0 = next_u32() % ap_slots;

			ctx_set_slot(&rc, &pmap, s0, false, 0, 0);
			if (s0 + 1U < ap_slots)
				query = s0 + 1U;
		} else if (mode == 3U) {
			/* Fragmented physical backing inside uniform contiguous region */
			uint32_t s0 = next_u32() % ap_slots;
			uint32_t len = 2U + (next_u32() % 96U);
			uint8_t perms = perm_lut[next_u32() % 3U];

			for (uint32_t k = 0; k < len && s0 + k < ap_slots; k++)
				ctx_set_slot(&rc, &pmap, s0 + k, true, perms,
					     (uint16_t)(next_u32() & 0x1ffU));
			query = s0 + (len / 2U);
			if (query >= ap_slots)
				query = s0;
		} else {
			/* Mutate small random cluster */
			uint32_t n = 1U + (next_u32() % 12U);

			for (uint32_t i = 0; i < n; i++) {
				uint32_t s = next_u32() % ap_slots;
				bool pres = (next_u32() & 3U) != 0U;
				uint8_t perms = perm_lut[next_u32() % 5U];

				ctx_set_slot(&rc, &pmap, s, pres, perms,
					     (uint16_t)(next_u32() & 0x1ffU));
				if (i == 0U)
					query = s;
			}
		}

		verify_select_against_oracle(&rc, &pmap, ap_start, ap_slots,
					     query,
					     (ap_start == APERTURE_START &&
					      ap_slots == APERTURE_SLOTS) ?
					     order_hist : NULL);
	}

	printf("RANDOM_FULL_APERTURE PASS cases=%u hist=[", num_cases);
	for (int o = 0; o <= (int)P4_PMP_MAX_ORDER; o++) {
		printf("%s%u", o ? "," : "", order_hist[o]);
		assert(order_hist[o] > 0);
	}
	printf("]\n");
}

/* Check the production-sized permission planes at every slot and around
 * the scratch, kmap, boot DTB, camera and framebuffer fixture carveouts.
 */
static void test_widened_aperture(void)
{
	const uint32_t start = 0x48800000U, end = 0x4bc00000U;
	const uint32_t slots = (end - start) / PAGE_SIZE_16;
	static const uint32_t holes[][2] = {
		{ 0x48800000U, 0x48810000U },
		{ 0x48900000U, 0x48f10000U },
		{ 0x49000000U, 0x491d0000U },
		{ 0x49300000U, 0x49600000U },
	};
	struct ref_ctx rc;
	struct p4_pmp_perm_map map;

	assert(slots == P4_PMP_MAX_SLOTS_CAP);
	ctx_zero(&rc, &map);
	for (uint32_t s = 0; s < slots; s++) {
		uint32_t addr = start + (s << PAGE_SHIFT_16);
		bool present = true;

		for (uint32_t h = 0; h < sizeof(holes) / sizeof(holes[0]); h++)
			if (addr >= holes[h][0] && addr < holes[h][1])
				present = false;
		ctx_set_slot(&rc, &map, s, present, P4_PMP_R | P4_PMP_W,
			     (uint16_t)(s % 512U));
	}
	for (uint32_t s = 0; s < slots; s++) {
		struct p4_pmp_range range;
		bool ok = p4_pmp_select_range(&map, start, slots, PAGE_SHIFT_16,
					      s, &range);

		verify_select_against_oracle(&rc, &map, start, slots, s, NULL);
		assert(ok == rc.present[s]);
		if (ok)
			for (uint32_t n = range.start_slot;
			     n < range.start_slot + range.nr_slots; n++)
				assert(rc.present[n]);
	}
	printf("WIDENED_APERTURE_HOLES PASS slots=%u\n", slots);
}

static void test_stateful_hw_fuzz(uint32_t ops_per_policy, uint32_t nr_slots)
{
	static const uint8_t perm_lut[3] = {
		P4_PMP_R,
		P4_PMP_R | P4_PMP_W,
		P4_PMP_R | P4_PMP_X,
	};
	struct ref_ctx rc;
	struct p4_pmp_perm_map pmap;
	struct pmp_hw_model hw;

	for (int pol = 0; pol < P4_PMP_EVICT_NR; pol++) {
		ctx_zero(&rc, &pmap);
		hw_model_init(&hw, nr_slots);

		/* Seed realistic process: text + data + big mmap + stack */
		for (uint32_t s = 0; s < 8U; s++)
			ctx_set_slot(&rc, &pmap, s, true, P4_PMP_R | P4_PMP_X, (uint16_t)(10U + s));
		for (uint32_t s = 8; s < 16U; s++)
			ctx_set_slot(&rc, &pmap, s, true, P4_PMP_R | P4_PMP_W, (uint16_t)(20U + s));
		for (uint32_t s = 64U; s < 192U; s++)
			ctx_set_slot(&rc, &pmap, s, true, P4_PMP_R | P4_PMP_W, (uint16_t)(300U - s));
		for (uint32_t s = 444U; s < 448U; s++)
			ctx_set_slot(&rc, &pmap, s, true, P4_PMP_R | P4_PMP_W, (uint16_t)s);
		hw_load_ctx(&hw, &pmap, 0, APERTURE_START + 0x100U,
			    APERTURE_START + (447U << PAGE_SHIFT_16),
			    (enum p4_pmp_evict_policy)pol);
		verify_hw_model_state(&hw, &rc);

		for (uint32_t op = 0; op < ops_per_policy; op++) {
			uint32_t kind = next_u32() % 10U;
			uint32_t keep_pc = APERTURE_START + ((next_u32() % 8U) << PAGE_SHIFT_16);
			uint32_t keep_sp = APERTURE_START + ((444U + (next_u32() % 4U)) << PAGE_SHIFT_16);

			if (kind < 4U) {
				/* Fault refill at random mapped slot */
				uint32_t s = next_u32() % APERTURE_SLOTS;
				struct p4_pmp_range r;

				if (p4_pmp_select_range(&pmap, APERTURE_START,
							APERTURE_SLOTS,
							PAGE_SHIFT_16, s, &r))
					hw_apply_range(&hw, &r, keep_pc, keep_sp,
						       (enum p4_pmp_evict_policy)pol);
			} else if (kind < 6U) {
				/* Map / expand adjacent region (no revocation needed) */
				uint32_t s0 = next_u32() % APERTURE_SLOTS;
				uint32_t len = 1U + (next_u32() % 16U);
				uint8_t p = perm_lut[next_u32() % 3U];
				bool upgraded_only = true;

				for (uint32_t k = 0; k < len && s0 + k < APERTURE_SLOTS; k++) {
					if (rc.present[s0 + k] && rc.perms[s0 + k] != p) {
						upgraded_only = false;
						break;
					}
				}
				for (uint32_t k = 0; k < len && s0 + k < APERTURE_SLOTS; k++)
					ctx_set_slot(&rc, &pmap, s0 + k, true, p,
						     (uint16_t)(next_u32() & 0x1ffU));
				if (!upgraded_only) {
					/* Permission change -> kernel flushes PMP */
					hw_clear_dyn(&hw);
				} else {
					/* Coalescing expansion can consolidate in-place */
					struct p4_pmp_range r;

					if (p4_pmp_select_range(&pmap, APERTURE_START,
								APERTURE_SLOTS,
								PAGE_SHIFT_16, s0, &r))
						hw_apply_range(&hw, &r, keep_pc, keep_sp,
							       (enum p4_pmp_evict_policy)pol);
				}
			} else if (kind < 8U) {
				/* mprotect / munmap / COW wrprotect -> revoke PMP! */
				uint32_t s0 = next_u32() % APERTURE_SLOTS;
				uint32_t len = 1U + (next_u32() % 32U);
				bool is_unmap = (next_u32() & 1U) != 0U;
				uint8_t np = is_unmap ? 0 : perm_lut[next_u32() % 3U];

				for (uint32_t k = 0; k < len && s0 + k < APERTURE_SLOTS; k++)
					ctx_set_slot(&rc, &pmap, s0 + k, !is_unmap, np,
						     rc.phys[s0 + k]);
				hw_clear_dyn(&hw);
			} else if (kind == 8U) {
				/* Context load (e.g. admission / switch_mm) */
				hw_load_ctx(&hw, &pmap, next_u32() % APERTURE_SLOTS,
					    keep_pc, keep_sp,
					    (enum p4_pmp_evict_policy)pol);
			} else {
				/* Install synthetic overlapping sequence to stress consolidation */
				uint32_t s0 = (next_u32() % 100U) & ~7U;
				uint8_t p = P4_PMP_R | P4_PMP_W;

				for (uint32_t k = 0; k < 8U; k++)
					ctx_set_slot(&rc, &pmap, s0 + k, true, p, (uint16_t)k);
				struct p4_pmp_range r1, r2, rbig;

				if (p4_pmp_select_range(&pmap, APERTURE_START, APERTURE_SLOTS,
							PAGE_SHIFT_16, s0, &rbig)) {
					r1 = (struct p4_pmp_range){
						.start_slot = s0, .nr_slots = 1,
						.base = APERTURE_START + (s0 << PAGE_SHIFT_16),
						.size = PAGE_SIZE_16, .order = 0, .perms = p
					};
					r2 = (struct p4_pmp_range){
						.start_slot = s0 + 2, .nr_slots = 2,
						.base = APERTURE_START + ((s0 + 2) << PAGE_SHIFT_16),
						.size = 2U * PAGE_SIZE_16, .order = 1, .perms = p
					};
					hw_apply_range(&hw, &r1, keep_pc, keep_sp,
						       (enum p4_pmp_evict_policy)pol);
					hw_apply_range(&hw, &r2, keep_pc, keep_sp,
						       (enum p4_pmp_evict_policy)pol);
					hw_apply_range(&hw, &rbig, keep_pc, keep_sp,
						       (enum p4_pmp_evict_policy)pol);
				}
			}
			verify_hw_model_state(&hw, &rc);
		}
	}
	printf("STATEFUL_HW_FUZZ PASS policies=%d ops_each=%u\n",
	       P4_PMP_EVICT_NR, ops_per_policy);
}

static void sim_eviction_policies(uint32_t nr_slots)
{
	struct ref_ctx rc;
	struct p4_pmp_perm_map pmap;
	struct pmp_hw_model hw;

	ctx_zero(&rc, &pmap);
	/* 4 MiB array at slots 64..127 (two 2 MiB grants) + 24 scattered slots at odd slots */
	for (uint32_t s = 64U; s < 128U; s++)
		ctx_set_slot(&rc, &pmap, s, true, P4_PMP_R | P4_PMP_W, (uint16_t)s);
	for (uint32_t i = 0; i < 24U; i++)
		ctx_set_slot(&rc, &pmap, 200U + i * 2U, true, P4_PMP_R | P4_PMP_W, (uint16_t)(200 + i));

	static const char *const names[P4_PMP_EVICT_NR] = {
		"RR", "LRU", "SIZE_LRU", "COST_AGE", "EXEC_LRU", "RANDOM"
	};

	for (int pol = 0; pol < P4_PMP_EVICT_NR; pol++) {
		uint32_t refills = 0, evictions = 0, evicted_pages = 0;
		uint32_t access_seq = 0;

		hw_model_init(&hw, nr_slots);
		hw_load_ctx(&hw, &pmap, 64U, 0, 0, (enum p4_pmp_evict_policy)pol);
		rng_state = 0xdeadbeefULL;

		for (uint32_t step = 0; step < 50000U; step++) {
			uint32_t s;

			/* 60% inside 4 MiB array, 40% across 24 scattered single pages */
			if ((next_u32() % 10U) < 6U)
				s = 64U + (next_u32() % 64U);
			else
				s = 200U + (next_u32() % 24U) * 2U;

			uint32_t addr = APERTURE_START + (s << PAGE_SHIFT_16);
			uint8_t perms;
			int slot;

			if (!hw_pmp_lookup(&hw, addr, &perms, &slot)) {
				struct p4_pmp_range r;
				struct p4_pmp_install_plan plan;

				assert(p4_pmp_select_range(&pmap, APERTURE_START,
							   APERTURE_SLOTS, PAGE_SHIFT_16, s, &r));
				assert(p4_pmp_plan_install(&hw.tbl, &r, 0, 0,
							   (enum p4_pmp_evict_policy)pol,
							   PAGE_SHIFT_16, &plan));
				if (!plan.already_exact) {
					uint32_t cm = plan.clear_mask;

					while (cm) {
						uint32_t k = p4_pmp_ctz32(cm);

						cm &= ~(1U << k);
						hw.pmpcfg[hw.dyn_slots[k]] = 0;
					}
					uint8_t csr = hw.dyn_slots[plan.target_idx];

					hw.pmpaddr[csr] = p4_pmp_napot_addr(r.base, r.size);
					hw.pmpcfg[csr] = P4_PMP_A_NAPOT | r.perms;
				}
				refills++;
				if (plan.evicted) {
					evictions++;
					evicted_pages += plan.evicted_pages;
				}
			}
			access_seq++;
		}
		(void)access_seq;
		printf("HOST_SIM policy=%s refills=%u evictions=%u evicted_pages=%u\n",
		       names[pol], refills, evictions, evicted_pages);
	}
}

static void test_exec_lru(void)
{
	const u32 base = APERTURE_START;
	const u32 page = 1U << PAGE_SHIFT_16;
	struct p4_pmp_table_state t, lru;
	struct p4_pmp_install_plan plan;
	struct p4_pmp_range code = {
		.base = base, .size = page, .perms = P4_PMP_R | P4_PMP_X,
	};
	struct p4_pmp_range data = {
		.base = base + page, .size = page, .perms = P4_PMP_R,
	};
	struct p4_pmp_range incoming = {
		.base = base + 2 * page, .size = page, .perms = P4_PMP_R,
	};

	p4_pmp_table_reset(&t, 2);
	assert(p4_pmp_plan_install(&t, &code, 0, 0, P4_PMP_EVICT_EXEC_LRU,
				   PAGE_SHIFT_16, &plan));
	assert(p4_pmp_plan_install(&t, &data, 0, 0, P4_PMP_EVICT_EXEC_LRU,
				   PAGE_SHIFT_16, &plan));
	lru = t;
	assert(p4_pmp_plan_install(&lru, &incoming, 0, 0, P4_PMP_EVICT_LRU,
				   PAGE_SHIFT_16, &plan));
	assert(plan.evicted && plan.target_idx == 0);

	assert(p4_pmp_plan_install(&t, &incoming, 0, 0, P4_PMP_EVICT_EXEC_LRU,
				   PAGE_SHIFT_16, &plan));
	assert(plan.evicted && plan.target_idx == 1);

	/* Permission replacement still takes priority over the sampled PC. */
	code.perms = P4_PMP_R;
	assert(p4_pmp_plan_install(&t, &code, base, 0, P4_PMP_EVICT_EXEC_LRU,
				   PAGE_SHIFT_16, &plan));
	assert(plan.consolidated && !plan.evicted && plan.target_idx == 0);
	assert(t.perms[0] == P4_PMP_R);
}

static void test_random_evict(void)
{
	const u32 page = 1U << PAGE_SHIFT_16;
	const u32 base = APERTURE_START;
	const u32 keep_pc = base + page;
	const u32 keep_sp = base + 4U * page;
	struct p4_pmp_table_state t, next;
	struct p4_pmp_install_plan plan;
	struct p4_pmp_range r = { .size = page, .perms = P4_PMP_R };
	u32 rng, i, counts[6] = {};

	p4_pmp_table_reset(&t, 6);
	rng = t.random_state;
	for (i = 0; i < 6; i++) {
		r.base = base + i * page;
		assert(p4_pmp_plan_install(&t, &r, keep_pc, keep_sp,
					   P4_PMP_EVICT_RANDOM, PAGE_SHIFT_16, &plan));
		assert(!plan.evicted && t.random_state == rng);
	}
	r.base = base + 7U * page;
	for (i = 0; i < 40000; i++) {
		next = t;
		next.random_state = rng;
		assert(p4_pmp_plan_install(&next, &r, keep_pc, keep_sp,
					   P4_PMP_EVICT_RANDOM, PAGE_SHIFT_16, &plan));
		assert(plan.evicted && plan.target_idx < 6 &&
		       plan.target_idx != 1 && plan.target_idx != 4);
		counts[plan.target_idx]++;
		rng = next.random_state;
	}
	for (i = 0; i < 6; i++) {
		if (i == 1 || i == 4)
			assert(counts[i] == 0);
		else
			assert(counts[i] > 9500 && counts[i] < 10500);
	}
	/* A deterministic seed gives identical selections and post-draw state. */
	next = t;
	assert(p4_pmp_plan_install(&next, &r, keep_pc, keep_sp,
				   P4_PMP_EVICT_RANDOM, PAGE_SHIFT_16, &plan));
	i = plan.target_idx;
	assert(p4_pmp_plan_install(&t, &r, keep_pc, keep_sp,
				   P4_PMP_EVICT_RANDOM, PAGE_SHIFT_16, &plan));
	assert(i == plan.target_idx && t.random_state == next.random_state);
	/* A same-address permission change never uses the random path. */
	r.base = keep_pc;
	r.perms = P4_PMP_R | P4_PMP_X;
	rng = t.random_state;
	assert(p4_pmp_plan_install(&t, &r, keep_pc, keep_sp,
				   P4_PMP_EVICT_RANDOM, PAGE_SHIFT_16, &plan));
	assert(!plan.evicted && plan.consolidated && plan.target_idx == 1 &&
	       t.random_state == rng);
	/* All protected: fail closed, do not evict or advance the generator. */
	p4_pmp_table_reset(&t, 1);
	r.base = keep_pc;
	assert(p4_pmp_plan_install(&t, &r, keep_pc, keep_sp,
				   P4_PMP_EVICT_RANDOM, PAGE_SHIFT_16, &plan));
	r.base = keep_pc + page;
	assert(!p4_pmp_plan_install(&t, &r, keep_pc, keep_sp,
				    P4_PMP_EVICT_RANDOM, PAGE_SHIFT_16, &plan));
	assert(t.used == 1 && t.random_state == 1U);
}

static void test_last_slot_and_small_rx(void)
{
	struct p4_pmp_table_state t;
	struct p4_pmp_install_plan plan;
	struct p4_pmp_range range = {
		.size = PAGE_SIZE_16,
		.nr_slots = 1,
		.perms = P4_PMP_R | P4_PMP_W,
	};
	u32 i;

	p4_pmp_table_reset(&t, 32);
	for (i = 0; i < 31; i++) {
		range.base = APERTURE_START + i * PAGE_SIZE_16;
		assert(p4_pmp_plan_install(&t, &range, 0, 0,
					   P4_PMP_EVICT_LRU, PAGE_SHIFT_16, &plan));
		assert(!plan.evicted && plan.target_idx == i);
	}
	range.base = 0x40404000U;
	range.size = 128;
	range.nr_slots = 0;
	range.perms = P4_PMP_R | P4_PMP_X;
	assert(p4_pmp_plan_install(&t, &range, range.base, APERTURE_START,
				   P4_PMP_EVICT_LRU, PAGE_SHIFT_16, &plan));
	assert(!plan.evicted && plan.target_idx == 31);
	assert(t.used == 32 && t.valid_bm == UINT32_MAX);
	assert(t.base[31] == range.base && t.size[31] == 128 && t.perms[31] == range.perms);
	range.base = APERTURE_START + 31 * PAGE_SIZE_16;
	range.size = PAGE_SIZE_16;
	range.nr_slots = 1;
	range.perms = P4_PMP_R | P4_PMP_W;
	assert(p4_pmp_plan_install(&t, &range, 0x40404000U, APERTURE_START,
				   P4_PMP_EVICT_LRU, PAGE_SHIFT_16, &plan));
	assert(plan.evicted && plan.target_idx != 0 && plan.target_idx != 31);
	puts("PASS: all 32 slots and 128-byte RX range");
}

int main(void)
{
	test_last_slot_and_small_rx();
	test_exec_lru();
	test_random_evict();
	test_exhaustive_small();
	test_widened_aperture();
	test_randomized_full_aperture(1500000U);
	for (uint32_t slots = P4_PMP_LEGACY_SLOTS; slots <= P4_PMP_SLOTS;
	     slots += P4_PMP_LEGACY_SLOTS) {
		printf("PMP hardware model: %u entries\n", slots);
		test_stateful_hw_fuzz(50000U, slots);
		sim_eviction_policies(slots);
	}
	printf("ALL HOST PROPERTY TESTS PASSED\n");
	return 0;
}
