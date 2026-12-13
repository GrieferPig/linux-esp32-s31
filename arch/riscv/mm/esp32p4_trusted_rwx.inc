// SPDX-License-Identifier: GPL-2.0-only

/*
 * COW-only trusted mode: a fixed RWX TOR base covers [P4_MMU_USER_START, P4_MMU_USER_END).
 * Empty slots are guarded by invalid (zero) MSPI0 MMU entries, kernel scratch/
 * pkmap/kmap live in [0x4bc00000, 0x4c000000), and active media reservations
 * receive an explicit TOR deny boundary. Dynamic PSRAM PMP write-guards (R|X)
 * are installed only for COW-eligible pages (zero page, file cache, and
 * non-exclusive shared anon pages) and are never evicted while the wide RWX
 * base is active.
 */
/* Scratch, used only with p4_hw_lock held. */
static const struct p4_pmp_perm_map p4_trusted_empty_map;
static struct p4_trusted_entry p4_trusted_plan[P4_PMP_DYN_MAX + P4_PMAC_MAX_SLOTS];
static struct p4_trusted_entry p4_trusted_pmp_plan[P4_PMP_DYN_MAX];
static struct p4_pmac_entry p4_trusted_pmac_plan[P4_PMAC_MAX_SLOTS];
static DECLARE_BITMAP(p4_t_valid, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_file, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_zero, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_anon, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_other, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_media_deny, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_foreign, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_pmac_deny, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_pmac_ro, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_demand_holes, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_guard_union, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_work_dirty, P4_MMU_USER_SLOT_CAP);

/*
 * Active-window (14-word) bitmap engine accelerated with RISC-V Zbb
 * bit-manipulation instructions (ctz, clz, cpop, andn) on Rev3+ silicon,
 * with fast word-level fallback on Rev1.3 silicon.
 */
static __always_inline u32 p4_ctz32(u32 x)
{
	if (p4_has_zbb) {
		u32 r;
		asm(".option push\n\t.option arch, +zbb\n\tctz %0, %1\n\t.option pop"
		    : "=r"(r) : "r"(x));
		return r;
	}
	return __ffs(x);
}

static __always_inline u32 p4_clz32(u32 x)
{
	if (p4_has_zbb) {
		u32 r;
		asm(".option push\n\t.option arch, +zbb\n\tclz %0, %1\n\t.option pop"
		    : "=r"(r) : "r"(x));
		return r;
	}
	return 31U - __fls(x);
}

static __always_inline u32 p4_cpop32(u32 x)
{
	if (p4_has_zbb) {
		u32 r;
		asm(".option push\n\t.option arch, +zbb\n\tcpop %0, %1\n\t.option pop"
		    : "=r"(r) : "r"(x));
		return r;
	}
	return hweight32(x);
}

static __always_inline u32 p4_andn32(u32 a, u32 b)
{
	if (p4_has_zbb) {
		u32 r;
		asm(".option push\n\t.option arch, +zbb\n\tandn %0, %1, %2\n\t.option pop"
		    : "=r"(r) : "r"(a), "r"(b));
		return r;
	}
	return a & ~b;
}

static __always_inline void p4_tbm_copy(unsigned long *dst, const unsigned long *src)
{
	u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;
	for (w = w0; w < w1; w++)
		dst[w] = src[w];
}

static __always_inline void p4_tbm_zero(unsigned long *dst)
{
	u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;
	for (w = w0; w < w1; w++)
		dst[w] = 0;
}

static __always_inline u32 p4_tbm_weight(const unsigned long *src)
{
	u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word, tot = 0;
	for (w = w0; w < w1; w++) {
		u32 v = (u32)src[w];
		if (v)
			tot += p4_cpop32(v);
	}
	return tot;
}

static __p4_sram_text unsigned int p4_tbm_find_last_bit(const unsigned long *bm)
{
	u32 w0 = p4_user_bm_first_word, w = p4_user_bm_end_word;

	while (w > w0) {
		u32 v = (u32)bm[--w];
		if (v)
			return (w << 5) + (31U - (u32)__builtin_clz(v));
	}
	return P4_MMU_USER_SLOTS;
}

static __always_inline void p4_tbm_build_guards(unsigned long *demand_holes,
						unsigned long *guard_union,
						u32 first_valid, u32 last_valid,
						const unsigned long *valid,
						const unsigned long *cow)
{
	u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;
	u32 fw = first_valid >> 5, lw = (last_valid - 1U) >> 5;

	for (w = w0; w < w1; w++) {
		u32 mask = 0;
		u32 h;

		if (w >= fw && w <= lw) {
			mask = ~0U;
			if (w == fw)
				mask &= (~0U << (first_valid & 31U));
			if (w == lw && (last_valid & 31U))
				mask &= ((1U << (last_valid & 31U)) - 1U);
		}
		h = p4_andn32(mask, (u32)valid[w]);
		demand_holes[w] = h;
		guard_union[w] = h | ((u32)cow[w] & mask);
	}
}

static __p4_sram_text unsigned int p4_tbm_find_next_bit(const unsigned long *bm,
							unsigned int end_bit,
							unsigned int start_bit)
{
	unsigned int min_bit = (unsigned int)p4_user_bm_first_word << 5;
	unsigned int w, w1 = p4_user_bm_end_word;
	u32 word;

	if (start_bit < min_bit)
		start_bit = min_bit;
	if (start_bit >= end_bit)
		return end_bit;
	w = start_bit >> 5;
	word = (u32)bm[w] & (~0U << (start_bit & 31));
	while (!word) {
		if (++w >= w1)
			return end_bit;
		word = (u32)bm[w];
	}
	start_bit = (w << 5) + p4_ctz32(word);
	return start_bit < end_bit ? start_bit : end_bit;
}

static __p4_sram_text unsigned int p4_tbm_find_next_zero_bit(const unsigned long *bm,
							     unsigned int end_bit,
							     unsigned int start_bit)
{
	unsigned int w, w1 = p4_user_bm_end_word;
	u32 word;

	if (start_bit >= end_bit)
		return end_bit;
	w = start_bit >> 5;
	word = ~(u32)bm[w] & (~0U << (start_bit & 31));
	while (!word) {
		if (++w >= w1)
			return end_bit;
		word = ~(u32)bm[w];
	}
	start_bit = (w << 5) + p4_ctz32(word);
	return start_bit < end_bit ? start_bit : end_bit;
}

enum p4_trusted_slot_class {
	P4_TSLOT_NONE = 0,
	P4_TSLOT_PLAIN_FILE_RO,
	P4_TSLOT_COW_ZERO,
	P4_TSLOT_COW_FILE,
	P4_TSLOT_COW_ANON,
	P4_TSLOT_COW_OTHER,
};

/*
 * Classify a mapped user PSRAM slot for the controlled COW-only experiment:
 * - Ordinary non-writable file mappings (no VM_WRITE in VMA, regardless of
 *   VM_MAYWRITE) share the wide RWX base with no write-guard.
 * - Currently writable private/file mappings with RO PTEs, shared zero pages,
 *   and forked non-exclusive anonymous pages retain COW write-guards.
 * - Exclusive writable private pages need no guard.
 */
static __p4_sram_text enum p4_trusted_slot_class
p4_trusted_classify_slot(struct esp32p4_mmu_ctx *ctx, u32 slot)
{
	u8 perms = p4_pmp_perm_map_get(&ctx->perm_map, slot);
	unsigned long pfn;
	struct folio *folio;
	struct page *page;

	if (!(perms & P4_PMP_R))
		return P4_TSLOT_NONE;
	if (!test_bit(slot, ctx->trusted_user_bm) ||
	    !p4_slot_matches_perms_locked(slot, ctx->slot_phys[slot], perms))
		return P4_TSLOT_COW_OTHER;
	if (perms & P4_PMP_W)
		return P4_TSLOT_NONE;
	pfn = PFN_DOWN(P4_MMU_PSRAM_BASE) + ctx->slot_phys[slot];
	if (!pfn_valid(pfn))
		return P4_TSLOT_COW_OTHER;
	if (is_zero_pfn(pfn))
		return P4_TSLOT_COW_ZERO;
	page = pfn_to_page(pfn);
	folio = page_folio(page);
	if (PageReserved(page) || folio_test_slab(folio))
		return P4_TSLOT_COW_OTHER;
	if (!folio_test_anon(folio))
		return test_bit(slot, ctx->vma_write_bm) ?
			P4_TSLOT_COW_FILE : P4_TSLOT_PLAIN_FILE_RO;
	return PageAnonExclusive(page) ? P4_TSLOT_NONE : P4_TSLOT_COW_ANON;
}

static __always_inline u32 p4_trusted_napot_pages(u32 slot, u32 remaining)
{
	u32 page = (P4_MMU_USER_START >> PAGE_SHIFT) + slot;
	u32 aligned = 1U << p4_ctz32(page);
	u32 max_pow2 = 1U << (31U - p4_clz32(remaining));

	return min(aligned, max_pow2);
}

static __p4_sram_text bool p4_trusted_program(struct p4_cpu_state *state, unsigned int index,
			       const struct p4_trusted_entry *entry)
{
	unsigned int slot = state->pmp_slots[index];

	p4_pmp_set(slot, entry->addr, entry->cfg);
	return p4_read_pmpaddr(slot) == entry->addr &&
	       p4_pmp_read_byte(slot) == entry->cfg;
}

/*
 * Compute the cheapest disjoint encoding. A TOR upper bound is also the
 * next entry's lower bound, so two touching guards can share a boundary.
 * NAPOT entries cannot supply that bound. The two-state recurrence tracks
 * whether the previous run ended with TOR; a gap always needs a new anchor.
 */
#define P4_TRUSTED_PLAN_INF (2 * P4_MMU_USER_SLOT_CAP + 1)
#define P4_TRUSTED_PLAN_SAMPLES 32

struct p4_trusted_run {
	u16 first, end;
	u8 perms, napot, prev[2], method;
};

struct p4_trusted_sample {
	u64 ns;
	u16 cpu, old, packed, budget, deny, ro, anchors;
	u16 kernel, holes, unknown, zero, anon_shared, file, other_ro;
};

static struct p4_trusted_run p4_trusted_runs[P4_MMU_USER_SLOT_CAP];
static struct p4_trusted_sample p4_trusted_samples[P4_TRUSTED_PLAN_SAMPLES];
static unsigned int p4_trusted_samples_total;
static u64 p4_trusted_paired_plans, p4_trusted_paired_old_fails;
static u64 p4_trusted_paired_saved, p4_trusted_paired_rescued;

static u8 p4_trusted_napot_count(u32 first, u32 end)
{
	u32 a = p4_trusted_napot_pages(first, end - first);

	if (first + a == end)
		return 1;
	return p4_trusted_napot_pages(first + a, end - first - a) == end - first - a ? 2 : 0;
}

static __p4_sram_text unsigned int p4_trusted_napot_total(u32 first, u32 end, unsigned int cap)
{
	unsigned int cnt = 0;

	while (first < end) {
		u32 pages = p4_trusted_napot_pages(first, end - first);

		cnt++;
		if (cnt > cap)
			return cap + 1;
		first += pages;
	}
	return cnt;
}

static __p4_sram_text unsigned int p4_trusted_plan_runs(unsigned int nr,
					unsigned int budget, unsigned int *deny,
					unsigned int *ro, unsigned int *anchors)
{
	unsigned int prev[2] = { 0, P4_TRUSTED_PLAN_INF };
	unsigned int i, total, last_end = P4_MMU_USER_SLOTS;
	unsigned int method, out = 0;
	bool anchored = false;

	if (!nr)
		return 0;

	for (i = 0; i < nr; i++) {
		struct p4_trusted_run *r = &p4_trusted_runs[i];
		unsigned int cheapest = prev[1] < prev[0];
		unsigned int tor0 = prev[0] + 2;
		unsigned int tor1 = prev[1] + (last_end == r->first ? 1 : 2);

		r->prev[0] = cheapest;
		r->prev[1] = tor1 < tor0;
		prev[0] = r->napot ? prev[cheapest] + r->napot : P4_TRUSTED_PLAN_INF;
		prev[1] = min(tor0, tor1);
		last_end = r->end;
	}

	method = prev[1] < prev[0];
	total = prev[method];
	for (i = nr; i-- > 0;) {
		struct p4_trusted_run *r = &p4_trusted_runs[i];

		r->method = method;
		method = r->prev[method];
	}

	last_end = P4_MMU_USER_SLOTS;
	for (i = 0; i < nr; i++) {
		const struct p4_trusted_run *r = &p4_trusted_runs[i];
		unsigned int before = out;

		if (r->method) {
			if (!anchored || last_end != r->first) {
				if (total <= budget)
					p4_trusted_plan[out] = (struct p4_trusted_entry) {
						(P4_MMU_USER_START + ((u32)r->first << PAGE_SHIFT)) >> 2, 0,
					};
				out++;
				(*anchors)++;
			}
			if (total <= budget)
				p4_trusted_plan[out] = (struct p4_trusted_entry) {
					(P4_MMU_USER_START + ((u32)r->end << PAGE_SHIFT)) >> 2,
					P4_PMP_A_TOR | r->perms,
				};
			out++;
		} else {
			u32 first = r->first;

			while (first < r->end) {
				u32 pages = p4_trusted_napot_pages(first, r->end - first);

				if (total <= budget)
					p4_trusted_plan[out] = (struct p4_trusted_entry) {
						p4_pmp_napot_addr(P4_MMU_USER_START + (first << PAGE_SHIFT),
								  pages << PAGE_SHIFT),
						P4_PMP_A_NAPOT | r->perms,
					};
				out++;
				first += pages;
			}
		}
		anchored = r->method;
		last_end = r->end;
		if (r->perms)
			*ro += out - before;
		else
			*deny += out - before;
	}
	return total;
}

static void p4_trusted_record_sample(unsigned int cpu, struct p4_trusted_sample row,
				     const unsigned long *media_deny,
				     const unsigned long *cow,
				     const unsigned long *valid)
{
	unsigned int s;

	for (s = 0; s < P4_MMU_USER_SLOTS; s++) {
		if (test_bit(s, media_deny) || test_bit(s, p4_kernel_va_bm))
			row.kernel++;
		else if (!test_bit(s, valid))
			row.holes++;

		if (test_bit(s, cow) && test_bit(s, p4_hw_installed_bm)) {
			unsigned long pfn = PFN_DOWN(P4_MMU_PSRAM_BASE) + p4_hw_installed_phys[s];
			struct page *page = pfn_to_page(pfn);
			struct folio *folio = page_folio(page);

			if (is_zero_pfn(pfn))
				row.zero++;
			else if (!folio_test_anon(folio))
				row.file++;
			else if (!PageAnonExclusive(page))
				row.anon_shared++;
			else
				row.other_ro++;
		}
	}
	row.cpu = cpu;
	row.ns = ktime_get_mono_fast_ns();
	p4_trusted_samples[p4_trusted_samples_total++ % P4_TRUSTED_PLAN_SAMPLES] = row;
}

static int p4_trusted_samples_show(struct seq_file *m, void *unused)
{
	struct p4_trusted_sample *samples;
	unsigned long flags;
	unsigned int n, first, i;

	samples = kmalloc_array(P4_TRUSTED_PLAN_SAMPLES, sizeof(*samples), GFP_KERNEL);
	if (!samples)
		return -ENOMEM;
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	n = min(p4_trusted_samples_total, (unsigned int)P4_TRUSTED_PLAN_SAMPLES);
	first = p4_trusted_samples_total - n;
	for (i = 0; i < n; i++)
		samples[i] = p4_trusted_samples[(first + i) % P4_TRUSTED_PLAN_SAMPLES];
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	seq_puts(m, "time_ns cpu old_fixed packed_fixed budget_fixed deny_slots ro_slots tor_anchors kernel_pages uninstalled_pages uncertified_pages zero_pages shared_anon_ro_pages file_ro_pages other_ro_pages\n");
	for (i = 0; i < n; i++) {
		const struct p4_trusted_sample *r = &samples[i];

		seq_printf(m, "%llu %u %u %u %u %u %u %u %u %u %u %u %u %u %u\n",
			   r->ns, r->cpu, r->old, r->packed, r->budget, r->deny, r->ro,
			   r->anchors, r->kernel, r->holes, r->unknown, r->zero,
			   r->anon_shared, r->file, r->other_ro);
	}
	kfree(samples);
	return 0;
}

static __p4_sram_text int p4_pmac_alloc_chain(const struct p4_cpu_state *state,
					      u32 used_bm, unsigned int len)
{
	unsigned int j, k;

	if (len > state->pmac_trusted_nr)
		return -1;
	for (j = 0; j + len <= state->pmac_trusted_nr; j++) {
		bool ok = true;

		for (k = 0; k < len; k++) {
			if (used_bm & BIT(j + k)) {
				ok = false;
				break;
			}
			if (k > 0 && state->pmac_trusted_slots[j + k] !=
			    state->pmac_trusted_slots[j + k - 1] + 1) {
				ok = false;
				break;
			}
		}
		if (ok)
			return (int)j;
	}
	return -1;
}

static __p4_sram_text bool p4_tcache_run_remove_one(struct p4_trusted_ctx_cache *tc, u16 s)
{
	u16 i;

	for (i = 0; i < tc->nr_runs; i++) {
		struct p4_trusted_cached_run *r = &tc->runs[i];

		if (s < r->first)
			return true;
		if (s >= r->end)
			continue;
		if (r->first == s && r->end == s + 1) {
			if (i + 1 < tc->nr_runs)
				memmove(r, r + 1, (tc->nr_runs - i - 1) * sizeof(*r));
			tc->nr_runs--;
		} else if (r->first == s) {
			r->first = s + 1;
			r->napot = p4_trusted_napot_count(r->first, r->end);
		} else if (r->end == s + 1) {
			r->end = s;
			r->napot = p4_trusted_napot_count(r->first, r->end);
		} else {
			u16 old_end = r->end;

			if (tc->nr_runs >= P4_TRUSTED_CACHE_MAX_RUNS)
				return false;
			if (i + 1 < tc->nr_runs)
				memmove(r + 2, r + 1, (tc->nr_runs - i - 1) * sizeof(*r));
			r->end = s;
			r->napot = p4_trusted_napot_count(r->first, s);
			r[1].first = s + 1;
			r[1].end = old_end;
			r[1].perms = r->perms;
			r[1].napot = p4_trusted_napot_count(s + 1, old_end);
			tc->nr_runs++;
		}
		return true;
	}
	return true;
}

static __p4_sram_text bool p4_tcache_run_insert_range(struct p4_trusted_ctx_cache *tc,
						      u16 f, u16 e, u8 perms)
{
	u16 idx = 0;
	bool merge_left, merge_right;

	if (f >= e)
		return true;
	while (idx < tc->nr_runs && tc->runs[idx].first < e)
		idx++;
	merge_left = idx > 0 && tc->runs[idx - 1].end == f &&
		     tc->runs[idx - 1].perms == perms;
	merge_right = idx < tc->nr_runs && tc->runs[idx].first == e &&
		      tc->runs[idx].perms == perms;
	if (merge_left && merge_right) {
		tc->runs[idx - 1].end = tc->runs[idx].end;
		tc->runs[idx - 1].napot = p4_trusted_napot_count(tc->runs[idx - 1].first,
								tc->runs[idx - 1].end);
		if (idx + 1 < tc->nr_runs)
			memmove(&tc->runs[idx], &tc->runs[idx + 1],
				(tc->nr_runs - idx - 1) * sizeof(tc->runs[0]));
		tc->nr_runs--;
	} else if (merge_left) {
		tc->runs[idx - 1].end = e;
		tc->runs[idx - 1].napot = p4_trusted_napot_count(tc->runs[idx - 1].first, e);
	} else if (merge_right) {
		tc->runs[idx].first = f;
		tc->runs[idx].napot = p4_trusted_napot_count(f, tc->runs[idx].end);
	} else {
		if (tc->nr_runs >= P4_TRUSTED_CACHE_MAX_RUNS)
			return false;
		if (idx < tc->nr_runs)
			memmove(&tc->runs[idx + 1], &tc->runs[idx],
				(tc->nr_runs - idx) * sizeof(tc->runs[0]));
		tc->runs[idx] = (struct p4_trusted_cached_run){
			.first = f, .end = e, .perms = perms,
			.napot = p4_trusted_napot_count(f, e),
		};
		tc->nr_runs++;
	}
	return true;
}

static __p4_sram_text void p4_tcache_update_slot_runs(struct p4_trusted_ctx_cache *tc,
						      u16 ds, bool in_resv, bool old_v, bool old_c,
						      bool new_v, bool new_c)
{
	bool ok = true;
	u8 old_g = old_v ? (old_c ? 2 : 0) : (in_resv ? 1 : 0);
	u8 new_g = new_v ? (new_c ? 2 : 0) : (in_resv ? 1 : 0);

	if (!tc->runs_valid || old_g == new_g)
		return;
	if (old_g != 0)
		ok = p4_tcache_run_remove_one(tc, ds);
	if (ok && new_g == 1)
		ok = p4_tcache_run_insert_range(tc, ds, ds + 1, 0);
	else if (ok && new_g == 2)
		ok = p4_tcache_run_insert_range(tc, ds, ds + 1, P4_PMP_R | P4_PMP_X);
	if (!ok)
		tc->runs_valid = false;
}

static __p4_sram_text bool p4_trusted_install_locked(unsigned int cpu, struct esp32p4_mmu_ctx *ctx,
					      u32 hint_slot, bool keep_wide)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	struct esp32p4_mmu_ctx *other = NULL;
	unsigned long *valid = p4_t_valid;
	unsigned long *cow = p4_t_cow;
	unsigned long *cow_file_bm = p4_t_cow_file;
	unsigned long *cow_zero_bm = p4_t_cow_zero;
	unsigned long *cow_anon_bm = p4_t_cow_anon;
	unsigned long *cow_other_bm = p4_t_cow_other;
	unsigned long *media_deny = p4_t_media_deny;
	unsigned long *foreign = p4_t_foreign;
	unsigned int peer, ng, deny = 0, ro = 0, anchors = 0, s;
	unsigned int pmp_budget, total_budget, pmp_ng = 0, pmac_active = 0;
	unsigned int nr = 0, old = 0, base_idx, old_ng = 0;
	unsigned int first_valid, last_valid;
	unsigned int plain_file_ro_cnt = 0, cow_file_cnt = 0;
	unsigned int cow_zero_cnt = 0, cow_anon_cnt = 0, cow_other_cnt = 0;
	u32 pmac_used_bm = 0, cur_va_gen;
	bool same_pmp = false, same_pmac = false, base_changed = false;
	struct p4_trusted_entry base_lo, base_hi;
	u64 now;

	(void)peer;
	if (!p4_trusted_enabled || READ_ONCE(p4_trusted_stopping) ||
	    !READ_ONCE(ctx->layout_ready) ||
	    !cpumask_empty(&p4_pending_harts) ||
	    state->pmp_nr_slots < 5 ||
	    state->pmp_slots[state->pmp_nr_slots - 1] !=
		    state->pmp_slots[state->pmp_nr_slots - 2] + 1 ||
	    (keep_wide && !state->trusted_wide))
		return false;

	/* Top 2 PMP slots hold bounding-box TOR RWX umbrella [first_valid, last_valid); reserve 2 for XIP/sigreturn. */
	pmp_budget = state->pmp_nr_slots - 4;
	total_budget = pmp_budget + state->pmac_trusted_nr;
	base_idx = state->pmp_nr_slots - 2;
	old_ng = keep_wide ? state->trusted_guards : 0;
	cur_va_gen = READ_ONCE(ctx->va_resv_gen);
	p4_tbm_copy(media_deny, p4_media_active_bm);

	/* Tier-1 fast path: reuse cached compiled PMAC+PMP plan on unchanged mm+hw. */
	if (cpu < P4_TRUSTED_CACHE_CPUS) {
		struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

		if (cplan->valid &&
		    cplan->map_gen == ctx->map_gen &&
		    cplan->perm_gen == ctx->perm_gen &&
		    cplan->hw_gen == p4_pmac_hw_gen &&
		    cplan->pmp_budget == pmp_budget &&
		    cplan->pmac_nr == state->pmac_trusted_nr) {
use_cached_plan:
			if (!cplan->ok) {
				atomic_inc(&p4_trusted_budget_fallbacks);
				return false;
			}
			if (hint_slot < P4_MMU_USER_SLOTS &&
			    !test_bit(hint_slot, ctx->tcache.valid_bm)) {
				p4_trusted_uncertified(P4_TRUSTED_INVALID_HINT);
				return false;
			}
			first_valid = cplan->base_first;
			last_valid = cplan->base_end;
			pmp_ng = cplan->pmp_ng;
			pmac_active = cplan->pmac_active;
			ro = cplan->ro_slots;
			deny = cplan->deny_slots;
			if (pmp_ng)
				memcpy(p4_trusted_pmp_plan, cplan->pmp_plan,
				       pmp_ng * sizeof(p4_trusted_pmp_plan[0]));
			if (state->pmac_trusted_nr)
				memcpy(p4_trusted_pmac_plan, cplan->pmac_plan,
				       state->pmac_trusted_nr * sizeof(p4_trusted_pmac_plan[0]));
			p4_tbm_copy(p4_t_pmac_deny, cplan->pmac_deny_bm);
			p4_tbm_copy(p4_t_pmac_ro, cplan->pmac_ro_bm);
			p4_tbm_copy(valid, ctx->tcache.valid_bm);
			p4_tbm_copy(cow, ctx->tcache.cow_bm);
			atomic_inc(&p4_trusted_plan_cache_hits);
			goto apply_plan;
		}
	}

	/*
	 * Tier-2 fast path: incremental re-classification using the 64-entry HW slot
	 * ring buffer + per-ctx dirty_slot (covers single-slot swaps, demand faults,
	 * and ping-pong context switches without scanning all 1024 HW slots).
	 */
	{
		struct p4_trusted_ctx_cache *tc = &ctx->tcache;
		u32 prev_map_gen = tc->cls_map_gen;
		u32 prev_perm_gen = tc->cls_perm_gen;
		u32 prev_hw_gen = tc->cls_hw_gen;
		u32 prev_va_gen = tc->cls_va_resv_gen;
		u32 hw_delta = p4_pmac_hw_gen - prev_hw_gen;
		bool hw_ring_ok = hw_delta <= P4_HW_RING_SIZE &&
				  (s32)(p4_hw_full_gen - prev_hw_gen) <= 0;
		bool va_changed = false;
		bool inc_ok = tc->cls_valid && !tc->dirty_all && hw_ring_ok;

		if (inc_ok) {
			u32 num_changed = 0, ch_slot = P4_MMU_USER_SLOTS;
			bool ch_old_v = false, ch_old_c = false, ch_new_v = false, ch_new_c = false;
			u32 step, w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;

			if (va_changed)
				tc->runs_valid = false;
			p4_tbm_copy(p4_t_work_dirty, tc->dirty_bm);
			p4_tbm_zero(tc->dirty_bm);
			for (step = 1; step <= hw_delta; step++) {
				u32 rs = p4_hw_ring_slot[(prev_hw_gen + step) & P4_HW_RING_MASK];
				if (rs < P4_MMU_USER_SLOTS)
					__set_bit(rs, p4_t_work_dirty);
			}

			for (w = w0; w < w1; w++) {
				u32 word = (u32)p4_t_work_dirty[w];

				while (word) {
					u32 ds = (w << 5) + p4_ctz32(word);
					bool old_v, old_c, new_v, new_c;

					word &= word - 1U;
					if (ds >= P4_MMU_USER_SLOTS)
						break;
					old_v = test_bit(ds, tc->valid_bm);
					old_c = test_bit(ds, tc->cow_bm);
					new_v = test_bit(ds, p4_hw_installed_bm) &&
						p4_pmp_perm_map_test(&ctx->perm_map, ds) &&
						ctx->slot_phys[ds] == p4_hw_installed_phys[ds] &&
						!test_bit(ds, p4_kernel_va_bm) &&
						!test_bit(ds, media_deny) &&
						!p4_pmac_gap_slot_held(ds);

					if (new_v) {
						u32 hw, want;
						enum p4_trusted_slot_class cls;

						if (!test_bit(ds, p4_hw_verified_bm)) {
							want = p4_hw_installed_phys[ds] |
							       P4_MMU_ACCESS_BIT | P4_MMU_VALID_BIT;
							writel(P4_MMU_USER_SLOT_BASE + ds, P4_MMU_ITEM_INDEX);
							hw = readl(P4_MMU_ITEM_CONTENT);
							if (hw != want) {
								tc->cls_valid = false;
								tc->runs_valid = false;
								p4_trusted_uncertified(P4_TRUSTED_HW_MMU);
								goto unlock;
							}
							__set_bit(ds, p4_hw_verified_bm);
						}
						cls = p4_trusted_classify_slot(ctx, ds);
						new_c = cls >= P4_TSLOT_COW_ZERO;
						if (!old_v) {
							__set_bit(ds, tc->valid_bm);
							tc->valid_pages++;
						}
						if (new_c != old_c)
							__assign_bit(ds, tc->cow_bm, new_c);
					} else {
						new_c = false;
						if (old_v) {
							__clear_bit(ds, tc->valid_bm);
							if (tc->valid_pages)
								tc->valid_pages--;
						}
						if (old_c)
							__clear_bit(ds, tc->cow_bm);
					}
					if (new_v != old_v || new_c != old_c) {
						if (tc->runs_valid) {
							if (tc->first_valid >= tc->last_valid ||
							    ds < tc->first_valid || ds >= tc->last_valid ||
							    (old_v && !new_v &&
							     (ds == tc->first_valid || ds + 1 == tc->last_valid))) {
								tc->runs_valid = false;
							} else {
								p4_tcache_update_slot_runs(tc, (u16)ds, true,
											   old_v, old_c, new_v, new_c);
							}
						}
						num_changed++;
						ch_slot = ds;
						ch_old_v = old_v;
						ch_old_c = old_c;
						ch_new_v = new_v;
						ch_new_c = new_c;
					}
				}
			}
			tc->cls_map_gen = ctx->map_gen;
			tc->cls_perm_gen = ctx->perm_gen;
			tc->cls_hw_gen = p4_pmac_hw_gen;
			tc->cls_va_resv_gen = cur_va_gen;

			if (num_changed == 0 && !va_changed && cpu < P4_TRUSTED_CACHE_CPUS) {
				struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

				if (cplan->valid &&
				    cplan->map_gen == prev_map_gen &&
				    cplan->perm_gen == prev_perm_gen &&
				    cplan->hw_gen == prev_hw_gen &&
				    cplan->pmp_budget == pmp_budget &&
				    cplan->pmac_nr == state->pmac_trusted_nr) {
					cplan->map_gen = ctx->map_gen;
					cplan->perm_gen = ctx->perm_gen;
					cplan->hw_gen = p4_pmac_hw_gen;
					cplan->va_resv_gen = cur_va_gen;
					goto use_cached_plan;
				}
			}

			/*
			 * Direct single-slot PMP patch: when exactly 1 slot cleared or installed a
			 * single-page NAPOT guard (demand-paging DENY or COW R|X) on an already-armed
			 * umbrella, patch that one PMP slot in place without re-planning or shifting.
			 */
			if (num_changed == 1 && !va_changed && keep_wide && state->trusted_wide &&
			    state->admitted_ctx == ctx &&
			    tc->runs_valid && cpu < P4_TRUSTED_CACHE_CPUS &&
			    !test_bit(ch_slot, state->pmac_trusted_deny) &&
			    !test_bit(ch_slot, state->pmac_trusted_ro) &&
			    ch_slot >= tc->first_valid && ch_slot < tc->last_valid &&
			    !(ch_old_v && !ch_new_v && (ch_slot == tc->first_valid || ch_slot + 1 == tc->last_valid)) &&
			    state->trusted_base_first == tc->first_valid &&
			    state->trusted_base_end == tc->last_valid &&
			    (hint_slot >= P4_MMU_USER_SLOTS || test_bit(hint_slot, tc->valid_bm))) {
				struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

				if (cplan->valid && cplan->ok &&
				    cplan->map_gen == prev_map_gen &&
				    cplan->perm_gen == prev_perm_gen &&
				    cplan->hw_gen == prev_hw_gen &&
				    cplan->pmp_budget == pmp_budget &&
				    cplan->pmac_nr == state->pmac_trusted_nr &&
				    cplan->pmp_ng == state->trusted_guards) {
					u32 want_addr = p4_pmp_napot_addr(
						P4_MMU_USER_START + (ch_slot << PAGE_SHIFT), PAGE_SIZE);
					unsigned int p;

					if (ch_new_v && !ch_new_c &&
					    ((!ch_old_v && !ch_old_c) || (ch_old_v && ch_old_c))) {
						u8 want_cfg = (!ch_old_v) ? P4_PMP_A_NAPOT :
							      (P4_PMP_A_NAPOT | P4_PMP_R | P4_PMP_X);

						for (p = 0; p < state->trusted_guards; p++) {
							if (state->trusted_guard_plan[p].cfg != want_cfg ||
							    state->trusted_guard_plan[p].addr != want_addr)
								continue;
							if (p + 1 < state->trusted_guards &&
							    (state->trusted_guard_plan[p + 1].cfg & P4_PMP_A_MASK) == P4_PMP_A_TOR)
								continue;
							p4_pmp_clear_slot(state->pmp_slots[p]);
							state->trusted_guard_plan[p] = (struct p4_trusted_entry){ 0, 0 };
							cplan->pmp_plan[p] = (struct p4_trusted_entry){ 0, 0 };
							__set_bit(ch_slot, state->trusted_covered);
							__clear_bit(ch_slot, state->trusted_ro);
							if (!ch_old_v) {
								if (cplan->deny_slots)
									cplan->deny_slots--;
								if (state->trusted_deny_slots)
									state->trusted_deny_slots--;
							} else {
								if (cplan->ro_slots)
									cplan->ro_slots--;
								if (state->trusted_ro_slots)
									state->trusted_ro_slots--;
							}
							cplan->map_gen = ctx->map_gen;
							cplan->perm_gen = ctx->perm_gen;
							cplan->hw_gen = p4_pmac_hw_gen;
							asm volatile("fence iorw, iorw" ::: "memory");
							atomic_inc(&p4_trusted_direct_patches);
							atomic_inc(&p4_trusted_fixed_guard_writes);
							atomic_inc(&p4_trusted_fixed_retained);
							atomic_inc(&p4_trusted_activations);
							atomic_inc(&p4_trusted_ranges);
							atomic_inc(&p4_trusted_rwx_ranges);
							atomic_inc(&p4_trusted_hart_activations[cpu]);
							atomic_add(tc->valid_pages, &p4_trusted_pages);
							return true;
						}
					} else if (ch_old_v && !ch_old_c &&
						   (!ch_new_v || (ch_new_v && ch_new_c))) {
						u8 new_cfg = (!ch_new_v) ? P4_PMP_A_NAPOT :
							     (P4_PMP_A_NAPOT | P4_PMP_R | P4_PMP_X);
						struct p4_trusted_entry ent = { want_addr, new_cfg };

						for (p = 0; p < state->trusted_guards; p++) {
							if (state->trusted_guard_plan[p].cfg != 0 ||
							    state->trusted_guard_plan[p].addr != 0)
								continue;
							if (p + 1 < state->trusted_guards &&
							    (state->trusted_guard_plan[p + 1].cfg & P4_PMP_A_MASK) == P4_PMP_A_TOR)
								continue;
							if (!p4_trusted_program(state, p, &ent))
								goto readback_failure;
							state->trusted_guard_plan[p] = ent;
							cplan->pmp_plan[p] = ent;
							if (!ch_new_v) {
								__clear_bit(ch_slot, state->trusted_covered);
								cplan->deny_slots++;
								state->trusted_deny_slots++;
							} else {
								__set_bit(ch_slot, state->trusted_ro);
								cplan->ro_slots++;
								state->trusted_ro_slots++;
							}
							cplan->map_gen = ctx->map_gen;
							cplan->perm_gen = ctx->perm_gen;
							cplan->hw_gen = p4_pmac_hw_gen;
							asm volatile("fence iorw, iorw" ::: "memory");
							atomic_inc(&p4_trusted_direct_patches);
							atomic_inc(&p4_trusted_fixed_guard_writes);
							atomic_inc(&p4_trusted_fixed_retained);
							atomic_inc(&p4_trusted_activations);
							atomic_inc(&p4_trusted_ranges);
							atomic_inc(&p4_trusted_rwx_ranges);
							atomic_inc(&p4_trusted_hart_activations[cpu]);
							atomic_add(tc->valid_pages, &p4_trusted_pages);
							return true;
						}
					}
				}
			}

			/*
			 * Direct single-guard PMAC patch: when exactly 1 interior slot opened or
			 * closed a single-page DENY hole on an already-armed umbrella, patch that
			 * single PMAC slot in-place with zero bitmap scan and zero full repack.
			 */
			if (num_changed == 1 && !va_changed && keep_wide && state->trusted_wide &&
			    state->admitted_ctx == ctx &&
			    tc->runs_valid && cpu < P4_TRUSTED_CACHE_CPUS &&
			    state->pmac_trusted_nr &&
			    ch_slot >= tc->first_valid && ch_slot < tc->last_valid &&
			    !(ch_old_v && !ch_new_v && (ch_slot == tc->first_valid || ch_slot + 1 == tc->last_valid)) &&
			    state->trusted_base_first == tc->first_valid &&
			    state->trusted_base_end == tc->last_valid &&
			    (hint_slot >= P4_MMU_USER_SLOTS || test_bit(hint_slot, tc->valid_bm))) {
				struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

				if (cplan->valid && cplan->ok &&
				    cplan->map_gen == prev_map_gen &&
				    cplan->perm_gen == prev_perm_gen &&
				    cplan->hw_gen == prev_hw_gen &&
				    cplan->pmp_budget == pmp_budget &&
				    cplan->pmac_nr == state->pmac_trusted_nr) {
					u32 want_addr = p4_pmp_napot_addr(
						P4_MMU_USER_START + (ch_slot << PAGE_SHIFT), PAGE_SIZE);
					unsigned int p;

					if (!ch_old_v && ch_new_v && !ch_new_c &&
					    test_bit(ch_slot, state->pmac_trusted_deny)) {
						for (p = 0; p < state->pmac_trusted_nr; p++) {
							if (state->pmac_trusted_plan[p].cfg == P4_PMAC_GAP_DENY &&
							    state->pmac_trusted_plan[p].addr == want_addr) {
								if (!p4_pmac_set_slot(state->pmac_trusted_slots[p],
										      P4_PMAC_GAP_OFF, 0))
									goto readback_failure;
								state->pmac_trusted_plan[p] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
								cplan->pmac_plan[p] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
								__clear_bit(ch_slot, state->pmac_trusted_deny);
								__clear_bit(ch_slot, cplan->pmac_deny_bm);
								__set_bit(ch_slot, state->trusted_covered);
								if (cplan->pmac_active)
									cplan->pmac_active--;
								if (cplan->deny_slots)
									cplan->deny_slots--;
								if (state->trusted_deny_slots)
									state->trusted_deny_slots--;
								cplan->map_gen = ctx->map_gen;
								cplan->perm_gen = ctx->perm_gen;
								cplan->hw_gen = p4_pmac_hw_gen;
								asm volatile("fence iorw, iorw" ::: "memory");
								atomic_inc(&p4_trusted_direct_patches);
								atomic_inc(&p4_trusted_pmac_writes);
								atomic_inc(&p4_trusted_fixed_retained);
								atomic_inc(&p4_trusted_activations);
								atomic_inc(&p4_trusted_ranges);
								atomic_inc(&p4_trusted_rwx_ranges);
								atomic_inc(&p4_trusted_hart_activations[cpu]);
								atomic_add(tc->valid_pages, &p4_trusted_pages);
								return true;
							}
						}
					} else if (ch_old_v && ch_old_c && ch_new_v && !ch_new_c &&
						   test_bit(ch_slot, state->pmac_trusted_ro)) {
						for (p = 0; p < state->pmac_trusted_nr; p++) {
							if (state->pmac_trusted_plan[p].cfg == P4_PMAC_GAP_RX &&
							    state->pmac_trusted_plan[p].addr == want_addr) {
								if (!p4_pmac_set_slot(state->pmac_trusted_slots[p],
										      P4_PMAC_GAP_OFF, 0))
									goto readback_failure;
								state->pmac_trusted_plan[p] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
								cplan->pmac_plan[p] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
								__clear_bit(ch_slot, state->pmac_trusted_ro);
								__clear_bit(ch_slot, cplan->pmac_ro_bm);
								__clear_bit(ch_slot, state->trusted_ro);
								if (cplan->pmac_active)
									cplan->pmac_active--;
								if (cplan->ro_slots)
									cplan->ro_slots--;
								if (state->trusted_ro_slots)
									state->trusted_ro_slots--;
								cplan->map_gen = ctx->map_gen;
								cplan->perm_gen = ctx->perm_gen;
								cplan->hw_gen = p4_pmac_hw_gen;
								asm volatile("fence iorw, iorw" ::: "memory");
								atomic_inc(&p4_trusted_direct_patches);
								atomic_inc(&p4_trusted_pmac_writes);
								atomic_inc(&p4_trusted_fixed_retained);
								atomic_inc(&p4_trusted_activations);
								atomic_inc(&p4_trusted_ranges);
								atomic_inc(&p4_trusted_rwx_ranges);
								atomic_inc(&p4_trusted_hart_activations[cpu]);
								atomic_add(tc->valid_pages, &p4_trusted_pages);
								return true;
							}
						}
					} else if ((cplan->pmac_active || state->trusted_guards >= pmp_budget) &&
						   ch_old_v && !ch_old_c &&
						   (!ch_new_v || (ch_new_v && ch_new_c))) {
						u32 new_cfg = (!ch_new_v) ? P4_PMAC_GAP_DENY : P4_PMAC_GAP_RX;
						for (p = 0; p < state->pmac_trusted_nr; p++) {
							if (state->pmac_trusted_plan[p].cfg == P4_PMAC_GAP_OFF &&
							    state->pmac_trusted_plan[p].addr == 0) {
								if (!p4_pmac_set_slot(state->pmac_trusted_slots[p],
										      new_cfg, want_addr))
									goto readback_failure;
								state->pmac_trusted_plan[p] = (struct p4_pmac_entry){ want_addr, new_cfg };
								cplan->pmac_plan[p] = (struct p4_pmac_entry){ want_addr, new_cfg };
								if (!ch_new_v) {
									__set_bit(ch_slot, state->pmac_trusted_deny);
									__set_bit(ch_slot, cplan->pmac_deny_bm);
									__clear_bit(ch_slot, state->trusted_covered);
									cplan->deny_slots++;
									state->trusted_deny_slots++;
								} else {
									__set_bit(ch_slot, state->pmac_trusted_ro);
									__set_bit(ch_slot, cplan->pmac_ro_bm);
									__set_bit(ch_slot, state->trusted_ro);
									cplan->ro_slots++;
									state->trusted_ro_slots++;
								}
								cplan->pmac_active++;
								cplan->map_gen = ctx->map_gen;
								cplan->perm_gen = ctx->perm_gen;
								cplan->hw_gen = p4_pmac_hw_gen;
								asm volatile("fence iorw, iorw" ::: "memory");
								atomic_inc(&p4_trusted_direct_patches);
								atomic_inc(&p4_trusted_pmac_writes);
								atomic_inc(&p4_trusted_fixed_retained);
								atomic_inc(&p4_trusted_activations);
								atomic_inc(&p4_trusted_ranges);
								atomic_inc(&p4_trusted_rwx_ranges);
								atomic_inc(&p4_trusted_hart_activations[cpu]);
								atomic_add(tc->valid_pages, &p4_trusted_pages);
								return true;
							}
						}
					}
				}
			}

			p4_tbm_copy(valid, tc->valid_bm);
			p4_tbm_copy(cow, tc->cow_bm);
			atomic_inc(&p4_trusted_cls_inc_hits);
			if (tc->runs_valid) {
				u16 i;

				if (hint_slot < P4_MMU_USER_SLOTS && !test_bit(hint_slot, valid)) {
					p4_trusted_uncertified(P4_TRUSTED_INVALID_HINT);
					goto unlock;
				}
				first_valid = tc->first_valid;
				last_valid = tc->last_valid;
				nr = tc->nr_runs;
				for (i = 0; i < nr; i++) {
					p4_trusted_runs[i] = (struct p4_trusted_run){
						.first = tc->runs[i].first,
						.end = tc->runs[i].end,
						.perms = tc->runs[i].perms,
						.napot = tc->runs[i].napot,
					};
					old += tc->runs[i].napot ?: 2;
				}
				atomic_inc(&p4_trusted_run_inc_hits);
				goto have_runs;
			}
			goto have_classified;
		}
	}

	/*
	 * Full scan fallback: unmapped/orphan HW slots stay outside `valid` and are
	 * blocked by the umbrella bounding box or one-off hole DENY guards.
	 */
	atomic_inc(&p4_trusted_cls_full_scans);
	p4_tbm_zero(valid);
	p4_tbm_zero(cow);
	for (s = p4_tbm_find_next_bit(p4_hw_installed_bm, P4_MMU_USER_SLOTS, 0);
	     s < P4_MMU_USER_SLOTS;
	     s = p4_tbm_find_next_bit(p4_hw_installed_bm, P4_MMU_USER_SLOTS, s + 1)) {
		bool in_ctx = p4_pmp_perm_map_test(&ctx->perm_map, s);
		bool in_other = other && p4_pmp_perm_map_test(&other->perm_map, s);
		bool ctx_match = in_ctx && ctx->slot_phys[s] == p4_hw_installed_phys[s];
		bool other_match = in_other && other->slot_phys[s] == p4_hw_installed_phys[s];
		u32 hw, want;
		bool need_cow;

		if (!ctx_match && !other_match)
			continue;
		if (test_bit(s, p4_kernel_va_bm) || p4_pmac_gap_slot_held(s))
			continue;
		if (!test_bit(s, p4_hw_verified_bm)) {
			want = p4_hw_installed_phys[s] | P4_MMU_ACCESS_BIT | P4_MMU_VALID_BIT;
			writel(P4_MMU_USER_SLOT_BASE + s, P4_MMU_ITEM_INDEX);
			hw = readl(P4_MMU_ITEM_CONTENT);
			if (hw != want) {
				p4_trusted_uncertified(P4_TRUSTED_HW_MMU);
				goto unlock;
			}
			__set_bit(s, p4_hw_verified_bm);
		}
		enum p4_trusted_slot_class cls_ctx = in_ctx ?
			p4_trusted_classify_slot(ctx, s) : P4_TSLOT_NONE;
		enum p4_trusted_slot_class cls_other = in_other ?
			p4_trusted_classify_slot(other, s) : P4_TSLOT_NONE;
		enum p4_trusted_slot_class cls = max(cls_ctx, cls_other);

		need_cow = cls >= P4_TSLOT_COW_ZERO;
		__set_bit(s, valid);
		if (need_cow) {
			__set_bit(s, cow);
			if (cls == P4_TSLOT_COW_FILE) {
				if (!cow_file_cnt++)
					bitmap_zero(cow_file_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_file_bm);
			} else if (cls == P4_TSLOT_COW_ZERO) {
				if (!cow_zero_cnt++)
					bitmap_zero(cow_zero_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_zero_bm);
			} else if (cls == P4_TSLOT_COW_ANON) {
				if (!cow_anon_cnt++)
					bitmap_zero(cow_anon_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_anon_bm);
			} else {
				if (!cow_other_cnt++)
					bitmap_zero(cow_other_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_other_bm);
			}
		} else if (cls == P4_TSLOT_PLAIN_FILE_RO) {
			plain_file_ro_cnt++;
		}
		if (!in_ctx)
			__set_bit(s, foreign);
	}

	/* Clear media_deny bits from valid so the bounding box excludes outer holes. */
	{
		u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;
		for (w = w0; w < w1; w++) {
			valid[w] = p4_andn32((u32)valid[w], (u32)media_deny[w]);
			ctx->tcache.valid_bm[w] = valid[w];
			ctx->tcache.cow_bm[w] = cow[w];
			ctx->tcache.dirty_bm[w] = 0;
		}
	}
	ctx->tcache.cls_map_gen = ctx->map_gen;
	ctx->tcache.cls_perm_gen = ctx->perm_gen;
	ctx->tcache.cls_hw_gen = p4_pmac_hw_gen;
	ctx->tcache.cls_va_resv_gen = cur_va_gen;
	ctx->tcache.valid_pages = (u16)p4_tbm_weight(valid);
	ctx->tcache.dirty_all = false;
	ctx->tcache.cls_valid = true;
	ctx->tcache.runs_valid = false;

have_classified:
	if (hint_slot < P4_MMU_USER_SLOTS && !test_bit(hint_slot, valid)) {
		p4_trusted_uncertified(P4_TRUSTED_INVALID_HINT);
		goto unlock;
	}
	first_valid = p4_tbm_find_next_bit(valid, P4_MMU_USER_SLOTS, 0);
	if (first_valid >= P4_MMU_USER_SLOTS)
		goto unlock;
	last_valid = p4_tbm_find_last_bit(valid) + 1;

	p4_trusted_plain_file_ro_pages += plain_file_ro_cnt;
	p4_trusted_cow_file_pages += cow_file_cnt;
	p4_trusted_cow_zero_pages += cow_zero_cnt;
	p4_trusted_cow_anon_pages += cow_anon_cnt;
	p4_trusted_cow_other_pages += cow_other_cnt;
	p4_trusted_peak_plain_file_ro_pages = max(p4_trusted_peak_plain_file_ro_pages, plain_file_ro_cnt);
	p4_trusted_peak_cow_file_pages = max(p4_trusted_peak_cow_file_pages, cow_file_cnt);
	p4_trusted_peak_cow_zero_pages = max(p4_trusted_peak_cow_zero_pages, cow_zero_cnt);
	p4_trusted_peak_cow_anon_pages = max(p4_trusted_peak_cow_anon_pages, cow_anon_cnt);
	p4_trusted_peak_cow_other_pages = max(p4_trusted_peak_cow_other_pages, cow_other_cnt);

	/*
	 * Correctness-only trusted mode: a single persistent TOR RWX umbrella covers
	 * [P4_MMU_USER_START, P4_MMU_USER_END). Guard ONLY:
	 *   1. Unmapped demand-paging slots belonging to this process (va_resv_bm & ~valid) -> DENY
	 *   2. Copy-on-write pages (valid & cow) -> R|X
	 * Everything else (empty gaps, foreign processes' pages) stays unguarded.
	 */
	p4_tbm_build_guards(p4_t_demand_holes, p4_t_guard_union,
			    first_valid, last_valid, valid, cow);

	for (s = p4_tbm_find_next_bit(p4_t_guard_union, P4_MMU_USER_SLOTS, 0);
	     s < P4_MMU_USER_SLOTS;
	     s = p4_tbm_find_next_bit(p4_t_guard_union, P4_MMU_USER_SLOTS, s)) {
		struct p4_trusted_run *r = &p4_trusted_runs[nr];
		u32 end;
		u8 perms;

		if (test_bit(s, p4_t_demand_holes)) {
			end = p4_tbm_find_next_zero_bit(p4_t_demand_holes, P4_MMU_USER_SLOTS, s + 1);
			perms = 0;
		} else {
			end = p4_tbm_find_next_zero_bit(cow, P4_MMU_USER_SLOTS, s + 1);
			perms = P4_PMP_R | P4_PMP_X;
		}
		*r = (struct p4_trusted_run) {
			.first = s, .end = end, .perms = perms,
			.napot = p4_trusted_napot_count(s, end),
		};
		old += r->napot ?: 2;
		nr++;
		s = end;
	}
	if (nr <= P4_TRUSTED_CACHE_MAX_RUNS) {
		unsigned int ri;

		ctx->tcache.first_valid = (u16)first_valid;
		ctx->tcache.last_valid = (u16)last_valid;
		ctx->tcache.nr_runs = (u16)nr;
		for (ri = 0; ri < nr; ri++) {
			ctx->tcache.runs[ri] = (struct p4_trusted_cached_run){
				.first = (u16)p4_trusted_runs[ri].first,
				.end = (u16)p4_trusted_runs[ri].end,
				.perms = p4_trusted_runs[ri].perms,
				.napot = (u8)p4_trusted_runs[ri].napot,
			};
		}
		ctx->tcache.runs_valid = true;
	} else {
		ctx->tcache.runs_valid = false;
	}

have_runs:
	p4_tbm_zero(p4_t_pmac_deny);
	p4_tbm_zero(p4_t_pmac_ro);
	for (s = 0; s < state->pmac_trusted_nr; s++)
		p4_trusted_pmac_plan[s] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };

	/* Stage 1: Try packing all runs into PMP first (zero PMAC overhead when it fits). */
	ng = p4_trusted_plan_runs(nr, pmp_budget, &deny, &ro, &anchors);

	/*
	 * Stage 2 (Spill-only): Only offload DENY and R|X guards to PMAC when the
	 * PMP budget overflows, starting with the cheapest NAPOT runs first.
	 */
	if (ng > pmp_budget && state->pmac_trusted_nr && nr) {
		unsigned int pmac_free = state->pmac_trusted_nr;
		unsigned int pass, i, keep = 0;

		deny = 0;
		ro = 0;
		anchors = 0;
		for (pass = 1; pass <= 4 && pmac_free >= pass; pass++) {
			for (i = 0; i < nr && pmac_free >= pass; i++) {
				struct p4_trusted_run *r = &p4_trusted_runs[i];
				unsigned int ncnt, chk;
				bool m_safe = true;
				u32 pmac_cfg;

				if (r->first == r->end ||
				    (r->perms != 0 && r->perms != (P4_PMP_R | P4_PMP_X)))
					continue;
				/* Never restrict kernel or media VAs in PMAC (PMAC applies to M-mode). */
				for (chk = r->first; chk < r->end; chk++) {
					if (test_bit(chk, p4_kernel_va_bm) || test_bit(chk, media_deny)) {
						m_safe = false;
						break;
					}
				}
				if (!m_safe)
					continue;
				ncnt = p4_trusted_napot_total(r->first, r->end, pass);
				if (ncnt != pass)
					continue;
				pmac_cfg = r->perms ? P4_PMAC_GAP_RX : P4_PMAC_GAP_DENY;
				{
					u32 f = r->first;

					while (f < r->end) {
						u32 pages = p4_trusted_napot_pages(f, r->end - f);
						int pos = p4_pmac_alloc_chain(state, pmac_used_bm, 1);

						if (pos < 0)
							break;
						p4_trusted_pmac_plan[pos] = (struct p4_pmac_entry){
							.addr = p4_pmp_napot_addr(P4_MMU_USER_START + (f << PAGE_SHIFT),
										  pages << PAGE_SHIFT),
							.cfg = pmac_cfg,
						};
						pmac_used_bm |= BIT(pos);
						pmac_active++;
						pmac_free--;
						if (r->perms)
							ro++;
						else
							deny++;
						f += pages;
					}
					if (f > r->first)
						bitmap_set(r->perms ? p4_t_pmac_ro : p4_t_pmac_deny,
							   r->first, f - r->first);
					r->first = f;
				}
			}
		}
		for (i = 0; i < nr; i++) {
			if (p4_trusted_runs[i].first < p4_trusted_runs[i].end)
				p4_trusted_runs[keep++] = p4_trusted_runs[i];
		}
		nr = keep;
		ng = p4_trusted_plan_runs(nr, pmp_budget, &deny, &ro, &anchors);
	}
	p4_trusted_paired_plans++;
	p4_trusted_paired_saved += (old > ng + pmac_active) ? (old - (ng + pmac_active)) : 0;
	if (old > total_budget) {
		p4_trusted_paired_old_fails++;
		if (ng <= pmp_budget)
			p4_trusted_paired_rescued++;
	}
	if (ng > pmp_budget) {
		struct p4_trusted_sample row = {
			.old = old + 1, .packed = ng + pmac_active + 1, .budget = pmp_budget + pmac_active + 1,
			.deny = deny, .ro = ro, .anchors = anchors,
		};

		p4_trusted_record_sample(cpu, row, media_deny, cow, valid);
		goto no_budget;
	}
	for (s = 0; s < ng; s++) {
		if ((p4_trusted_plan[s].cfg & P4_PMP_A_MASK) == P4_PMP_A_TOR &&
		    (!pmp_ng || state->pmp_slots[pmp_ng] != state->pmp_slots[pmp_ng - 1] + 1))
			goto no_budget;
		p4_trusted_pmp_plan[pmp_ng++] = p4_trusted_plan[s];
	}

	if (cpu < P4_TRUSTED_CACHE_CPUS) {
		struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

		cplan->map_gen = ctx->map_gen;
		cplan->perm_gen = ctx->perm_gen;
		cplan->hw_gen = p4_pmac_hw_gen;
		cplan->va_resv_gen = cur_va_gen;
		cplan->base_first = first_valid;
		cplan->base_end = last_valid;
		cplan->pmp_ng = pmp_ng;
		cplan->pmac_active = pmac_active;
		cplan->ro_slots = ro;
		cplan->deny_slots = deny;
		cplan->pmp_budget = pmp_budget;
		cplan->pmac_nr = state->pmac_trusted_nr;
		if (pmp_ng)
			memcpy(cplan->pmp_plan, p4_trusted_pmp_plan,
			       pmp_ng * sizeof(p4_trusted_pmp_plan[0]));
		if (state->pmac_trusted_nr)
			memcpy(cplan->pmac_plan, p4_trusted_pmac_plan,
			       state->pmac_trusted_nr * sizeof(p4_trusted_pmac_plan[0]));
		bitmap_copy(cplan->pmac_deny_bm, p4_t_pmac_deny, P4_MMU_USER_SLOTS);
		bitmap_copy(cplan->pmac_ro_bm, p4_t_pmac_ro, P4_MMU_USER_SLOTS);
		cplan->ok = true;
		cplan->valid = true;
	}

apply_plan:
	/* Bounding-box TOR RWX umbrella covering [first_valid, last_valid). */
	base_lo = (struct p4_trusted_entry){
		(P4_MMU_USER_START + ((u32)first_valid << PAGE_SHIFT)) >> 2, 0,
	};
	base_hi = (struct p4_trusted_entry){
		(P4_MMU_USER_START + ((u32)last_valid << PAGE_SHIFT)) >> 2,
		P4_PMP_A_TOR | P4_PMP_R | P4_PMP_W | P4_PMP_X,
	};
	base_changed = !keep_wide ||
		       state->trusted_base_first != first_valid ||
		       state->trusted_base_end != last_valid;
	same_pmp = keep_wide && pmp_ng == old_ng &&
		   (!pmp_ng || !memcmp(state->trusted_guard_plan, p4_trusted_pmp_plan,
				       pmp_ng * sizeof(p4_trusted_pmp_plan[0])));
	same_pmac = keep_wide &&
		    (!state->pmac_trusted_nr ||
		     !memcmp(state->pmac_trusted_plan, p4_trusted_pmac_plan,
			     state->pmac_trusted_nr * sizeof(p4_trusted_pmac_plan[0])));

	if (keep_wide && !same_pmp && pmp_ng != old_ng) {
		/* Clear dynamic XIP/sigreturn slots if PMP guard count shifted. */
		for (s = old_ng; s < base_idx; s++)
			p4_pmp_clear_slot(state->pmp_slots[s]);
		p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots - pmp_ng - 2);
		state->pmp_table.random_state = p4_pmp_seed_for_cpu(cpu);
	}

	/* Step A: install/update active PMP and PMAC guards before widening the umbrella. */
	if (!same_pmp) {
		for (s = 0; s < pmp_ng; s++) {
			if (keep_wide && s < old_ng &&
			    state->trusted_guard_plan[s].addr == p4_trusted_pmp_plan[s].addr &&
			    state->trusted_guard_plan[s].cfg == p4_trusted_pmp_plan[s].cfg)
				continue;
			if (!p4_trusted_program(state, s, &p4_trusted_pmp_plan[s]))
				goto readback_failure;
			atomic_inc(&p4_trusted_fixed_guard_writes);
		}
	}
	if (!same_pmac) {
		for (s = 0; s < state->pmac_trusted_nr; s++) {
			if (p4_trusted_pmac_plan[s].cfg == P4_PMAC_GAP_OFF &&
			    p4_trusted_pmac_plan[s].addr == 0)
				continue;
			if (keep_wide &&
			    state->pmac_trusted_plan[s].addr == p4_trusted_pmac_plan[s].addr &&
			    state->pmac_trusted_plan[s].cfg == p4_trusted_pmac_plan[s].cfg)
				continue;
			if (!p4_pmac_set_slot(state->pmac_trusted_slots[s],
					      p4_trusted_pmac_plan[s].cfg,
					      p4_trusted_pmac_plan[s].addr))
				goto readback_failure;
			atomic_inc(&p4_trusted_pmac_writes);
		}
	}

	/* Step B: arm or update the bounding-box TOR RWX umbrella. */
	if (base_changed) {
		asm volatile("fence iorw, iorw" ::: "memory");
		if (!p4_trusted_program(state, base_idx, &base_lo) ||
		    !p4_trusted_program(state, base_idx + 1, &base_hi))
			goto readback_failure;
	}

	/* Step C: remove stale PMP/PMAC guards (e.g., holes that are now mapped). */
	if (!same_pmp) {
		if (keep_wide && pmp_ng < old_ng) {
			asm volatile("fence iorw, iorw" ::: "memory");
			for (s = pmp_ng; s < old_ng; s++)
				p4_pmp_clear_slot(state->pmp_slots[s]);
		}
		if (pmp_ng)
			memcpy(state->trusted_guard_plan, p4_trusted_pmp_plan,
			       pmp_ng * sizeof(p4_trusted_pmp_plan[0]));
	}
	if (!same_pmac) {
		for (s = 0; s < state->pmac_trusted_nr; s++) {
			if (p4_trusted_pmac_plan[s].cfg != P4_PMAC_GAP_OFF ||
			    p4_trusted_pmac_plan[s].addr != 0)
				continue;
			if (state->pmac_trusted_plan[s].cfg == P4_PMAC_GAP_OFF &&
			    state->pmac_trusted_plan[s].addr == 0)
				continue;
			if (!p4_pmac_set_slot(state->pmac_trusted_slots[s],
					      P4_PMAC_GAP_OFF, 0))
				goto readback_failure;
			atomic_inc(&p4_trusted_pmac_writes);
		}
		if (state->pmac_trusted_nr)
			memcpy(state->pmac_trusted_plan, p4_trusted_pmac_plan,
			       state->pmac_trusted_nr * sizeof(p4_trusted_pmac_plan[0]));
	}

	state->trusted_guards = pmp_ng;
	state->trusted_base_first = first_valid;
	state->trusted_base_end = last_valid;
	if (keep_wide) {
		atomic_inc(&p4_trusted_fixed_retained);
	} else {
		state->trusted_wide = 1;
		p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots - pmp_ng - 2);
		state->pmp_table.random_state = p4_pmp_seed_for_cpu(cpu);
		now = ktime_get_mono_fast_ns();
		state->trusted_since_ns = now;
		p4_trusted_full_enter_locked(cpu, now);
	}
	bitmap_copy(state->trusted_covered, valid, P4_MMU_USER_SLOTS);
	bitmap_copy(state->trusted_ro, cow, P4_MMU_USER_SLOTS);
	bitmap_copy(state->trusted_deny, media_deny, P4_MMU_USER_SLOTS);
	bitmap_copy(state->pmac_trusted_deny, p4_t_pmac_deny, P4_MMU_USER_SLOTS);
	bitmap_copy(state->pmac_trusted_ro, p4_t_pmac_ro, P4_MMU_USER_SLOTS);
	state->trusted_peer_ctx = other;
	atomic_inc(&p4_trusted_activations);
	atomic_inc(&p4_trusted_ranges);
	atomic_inc(&p4_trusted_rwx_ranges);
	atomic_inc(&p4_trusted_hart_activations[cpu]);
	p4_trusted_max_range_pages = P4_MMU_USER_SLOTS;
	atomic_add(ctx->tcache.cls_valid ? ctx->tcache.valid_pages :
		   bitmap_weight(valid, P4_MMU_USER_SLOTS), &p4_trusted_pages);
	if (other)
		atomic_add(bitmap_weight(foreign, P4_MMU_USER_SLOTS), &p4_trusted_foreign_pages);
	atomic_add(ro, &p4_trusted_guard_installs);
	atomic_add(deny, &p4_trusted_deny_installs);
	if (pmac_active)
		atomic_add(pmac_active, &p4_trusted_pmac_guards);
	state->trusted_ro_slots = ro;
	state->trusted_deny_slots = deny;
	p4_trusted_peak_guards = max(p4_trusted_peak_guards, ro);
	p4_trusted_peak_deny_guards = max(p4_trusted_peak_deny_guards, deny);
	if (!same_pmp || !same_pmac || base_changed)
		asm volatile("fence iorw, iorw; fence.i" ::: "memory");
	if (other)
		raw_spin_unlock(&other->lock);
	return true;

no_budget:
	if (cpu < P4_TRUSTED_CACHE_CPUS) {
		struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

		cplan->map_gen = ctx->map_gen;
		cplan->perm_gen = ctx->perm_gen;
		cplan->hw_gen = p4_pmac_hw_gen;
		cplan->va_resv_gen = cur_va_gen;
		cplan->pmp_budget = pmp_budget;
		cplan->pmac_nr = state->pmac_trusted_nr;
		cplan->ok = false;
		cplan->valid = true;
	}
	p4_trusted_budget_needed = max(p4_trusted_budget_needed, ng + 2);
	atomic_inc(&p4_trusted_budget_fallbacks);
	goto unlock;

readback_failure:
	if (cpu < P4_TRUSTED_CACHE_CPUS)
		ctx->tcache.plan[cpu].valid = false;
	atomic_inc(&p4_trusted_readback_fallbacks);
	for (s = 0; s < state->pmac_trusted_nr; s++) {
		p4_pmac_set_slot(state->pmac_trusted_slots[s], P4_PMAC_GAP_OFF, 0);
		state->pmac_trusted_plan[s] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
	}
	bitmap_zero(state->pmac_trusted_deny, P4_MMU_USER_SLOTS);
	bitmap_zero(state->pmac_trusted_ro, P4_MMU_USER_SLOTS);
	p4_pmp_clear_dyn(cpu);
unlock:
	if (other)
		raw_spin_unlock(&other->lock);
	return false;
}

