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
static struct p4_trusted_entry p4_trusted_plan[P4_PMP_DYN_MAX];
static DECLARE_BITMAP(p4_t_valid, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_file, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_zero, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_anon, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_other, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_media_deny, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_foreign, P4_MMU_USER_SLOT_CAP);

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

static bool p4_trusted_slot_needs_cow(struct esp32p4_mmu_ctx *ctx, u32 slot)
{
	return p4_trusted_classify_slot(ctx, slot) >= P4_TSLOT_COW_ZERO;
}

static u32 p4_trusted_napot_pages(u32 slot, u32 remaining)
{
	u32 page = (P4_MMU_USER_START >> PAGE_SHIFT) + slot;
	u32 aligned = page & -page;

	return min(aligned, (u32)rounddown_pow_of_two(remaining));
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
	unsigned int peer, ng, deny = 0, ro = 0, anchors = 0, s, budget;
	unsigned int nr = 0, old = 0, base_idx, old_ng = 0;
	unsigned int plain_file_ro_cnt = 0, cow_file_cnt = 0;
	unsigned int cow_zero_cnt = 0, cow_anon_cnt = 0, cow_other_cnt = 0;
	bool same_guards = false;
	u64 now;

	if (!p4_trusted_enabled || READ_ONCE(p4_trusted_stopping) ||
	    !p4_sync_fault_bus_ready ||
	    !cpumask_subset(cpu_online_mask, &p4_sync_fault_harts) ||
	    !cpumask_empty(&p4_pending_harts) ||
	    state->pmp_nr_slots < 5 ||
	    state->pmp_slots[state->pmp_nr_slots - 1] !=
	    state->pmp_slots[state->pmp_nr_slots - 2] + 1)
		return false;

	/* Two entries at top for the full TOR base; reserve two for XIP/sigreturn. */
	budget = state->pmp_nr_slots - 4;
	base_idx = state->pmp_nr_slots - 2;
	old_ng = keep_wide ? state->trusted_guards : 0;
	bitmap_zero(valid, P4_MMU_USER_SLOTS);
	bitmap_zero(cow, P4_MMU_USER_SLOTS);
	bitmap_copy(media_deny, p4_media_active_bm, P4_MMU_USER_SLOTS);
	bitmap_zero(foreign, P4_MMU_USER_SLOTS);

	for_each_online_cpu(peer) {
		struct esp32p4_mmu_ctx *owner = p4_cpus[peer].admitted_ctx;

		if (peer == cpu || !p4_cpu_has_grants_locked(peer) ||
		    !owner || owner == ctx)
			continue;
		if (!raw_spin_trylock(&owner->lock)) {
			p4_trusted_uncertified(P4_TRUSTED_PEER_LOCK);
			return false;
		}
		if (p4_cpus[peer].admitted_map_gen != owner->map_gen) {
			raw_spin_unlock(&owner->lock);
			p4_trusted_uncertified(P4_TRUSTED_PEER_MAP_GEN);
			return false;
		}
		if (p4_cpus[peer].admitted_perm_gen != owner->perm_gen) {
			raw_spin_unlock(&owner->lock);
			p4_trusted_uncertified(P4_TRUSTED_PEER_PERM_GEN);
			return false;
		}
		other = owner;
		break;
	}

	/* Never leave orphan translations from non-admitted contexts valid in MSPI0 MMU. */
	for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
		bool in_ctx = p4_pmp_perm_map_test(&ctx->perm_map, s);
		bool in_other = other && p4_pmp_perm_map_test(&other->perm_map, s);
		bool ctx_match = in_ctx && ctx->slot_phys[s] == p4_hw_installed_phys[s];
		bool other_match = in_other && other->slot_phys[s] == p4_hw_installed_phys[s];

		if (!ctx_match && !other_match &&
		    !test_bit(s, p4_kernel_va_bm) && !p4_pmac_gap_slot_held(s)) {
			if (p4_hw_user_unmap_locked(s) != 0) {
				p4_trusted_uncertified(P4_TRUSTED_ORPHAN_UNMAP);
				goto unlock;
			}
		}
	}

	for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
		bool in_ctx = p4_pmp_perm_map_test(&ctx->perm_map, s);
		bool in_other = other && p4_pmp_perm_map_test(&other->perm_map, s);
		u32 hw, want;
		bool need_cow;

		if (test_bit(s, p4_kernel_va_bm) || p4_pmac_gap_slot_held(s)) {
			p4_trusted_uncertified(P4_TRUSTED_KERNEL_OR_GAP);
			goto unlock;
		}
		if (in_ctx && ctx->slot_phys[s] != p4_hw_installed_phys[s]) {
			p4_trusted_uncertified(P4_TRUSTED_LOCAL_PHYS);
			goto unlock;
		}
		if (in_other && other->slot_phys[s] != p4_hw_installed_phys[s]) {
			p4_trusted_uncertified(P4_TRUSTED_PEER_PHYS);
			goto unlock;
		}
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
		if (need_cow && test_bit(s, p4_hw_installed_writable)) {
			p4_trusted_uncertified(P4_TRUSTED_COW_WRITABLE);
			goto unlock;
		}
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

	if (hint_slot < P4_MMU_USER_SLOTS && !test_bit(hint_slot, valid)) {
		p4_trusted_uncertified(P4_TRUSTED_INVALID_HINT);
		goto unlock;
	}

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
	if (cow_file_cnt) {
		unsigned int cs = 0, slots = 0;

		for (cs = find_first_bit(cow_file_bm, P4_MMU_USER_SLOTS); cs < P4_MMU_USER_SLOTS;) {
			unsigned int ce = find_next_zero_bit(cow_file_bm, P4_MMU_USER_SLOTS, cs);
			unsigned int n = p4_trusted_napot_count(cs, ce);

			slots += n ?: 2;
			cs = find_next_bit(cow_file_bm, P4_MMU_USER_SLOTS, ce);
		}
		p4_trusted_peak_cow_file_slots = max(p4_trusted_peak_cow_file_slots, slots);
	}
	if (cow_zero_cnt) {
		unsigned int cs = 0, slots = 0;

		for (cs = find_first_bit(cow_zero_bm, P4_MMU_USER_SLOTS); cs < P4_MMU_USER_SLOTS;) {
			unsigned int ce = find_next_zero_bit(cow_zero_bm, P4_MMU_USER_SLOTS, cs);
			unsigned int n = p4_trusted_napot_count(cs, ce);

			slots += n ?: 2;
			cs = find_next_bit(cow_zero_bm, P4_MMU_USER_SLOTS, ce);
		}
		p4_trusted_peak_cow_zero_slots = max(p4_trusted_peak_cow_zero_slots, slots);
	}
	if (cow_anon_cnt) {
		unsigned int cs = 0, slots = 0;

		for (cs = find_first_bit(cow_anon_bm, P4_MMU_USER_SLOTS); cs < P4_MMU_USER_SLOTS;) {
			unsigned int ce = find_next_zero_bit(cow_anon_bm, P4_MMU_USER_SLOTS, cs);
			unsigned int n = p4_trusted_napot_count(cs, ce);

			slots += n ?: 2;
			cs = find_next_bit(cow_anon_bm, P4_MMU_USER_SLOTS, ce);
		}
		p4_trusted_peak_cow_anon_slots = max(p4_trusted_peak_cow_anon_slots, slots);
	}
	if (cow_other_cnt) {
		unsigned int cs = 0, slots = 0;

		for (cs = find_first_bit(cow_other_bm, P4_MMU_USER_SLOTS); cs < P4_MMU_USER_SLOTS;) {
			unsigned int ce = find_next_zero_bit(cow_other_bm, P4_MMU_USER_SLOTS, cs);
			unsigned int n = p4_trusted_napot_count(cs, ce);

			slots += n ?: 2;
			cs = find_next_bit(cow_other_bm, P4_MMU_USER_SLOTS, ce);
		}
		p4_trusted_peak_cow_other_slots = max(p4_trusted_peak_cow_other_slots, slots);
	}

	/*
	 * Install PMP entries only for active media boundaries (DENY) and
	 * genuine COW pages (R|X write-guards). Empty slots stay zero in
	 * MSPI0 MMU; ordinary private/RO/NX pages share the RWX base.
	 */
	for (s = 0; s < P4_MMU_USER_SLOTS;) {
		struct p4_trusted_run *r = &p4_trusted_runs[nr];
		u32 end;
		u8 perms;

		if (test_bit(s, media_deny)) {
			end = find_next_zero_bit(media_deny, P4_MMU_USER_SLOTS, s);
			perms = 0;
		} else if (test_bit(s, cow)) {
			end = find_next_zero_bit(cow, P4_MMU_USER_SLOTS, s);
			perms = P4_PMP_R | P4_PMP_X;
		} else {
			s++;
			continue;
		}
		*r = (struct p4_trusted_run) {
			.first = s, .end = end, .perms = perms,
			.napot = p4_trusted_napot_count(s, end),
		};
		old += r->napot ?: 2;
		nr++;
		s = end;
	}
	ng = p4_trusted_plan_runs(nr, budget, &deny, &ro, &anchors);
	p4_trusted_paired_plans++;
	p4_trusted_paired_saved += old - ng;
	if (old > budget) {
		p4_trusted_paired_old_fails++;
		if (ng <= budget)
			p4_trusted_paired_rescued++;
	}
	if (ng > budget) {
		struct p4_trusted_sample row = {
			.old = old + 2, .packed = ng + 2, .budget = budget + 2,
			.deny = deny, .ro = ro, .anchors = anchors,
		};

		p4_trusted_record_sample(cpu, row, media_deny, cow, valid);
		goto no_budget;
	}
	for (s = 0; s < ng; s++) {
		if ((p4_trusted_plan[s].cfg & P4_PMP_A_MASK) == P4_PMP_A_TOR &&
		    (!s || state->pmp_slots[s] != state->pmp_slots[s - 1] + 1))
			goto no_budget;
	}

	same_guards = keep_wide && ng == old_ng &&
		      (!ng || !memcmp(state->trusted_guard_plan, p4_trusted_plan,
				      ng * sizeof(p4_trusted_plan[0])));
	if (keep_wide && !same_guards && ng != old_ng) {
		/* Clear dynamic XIP/sigreturn slots if guard count shifted. */
		for (s = old_ng; s < base_idx; s++)
			p4_pmp_clear_slot(state->pmp_slots[s]);
		p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots - ng - 2);
		state->pmp_table.random_state = p4_pmp_seed_for_cpu(cpu);
	}
	if (!same_guards) {
		for (s = 0; s < ng; s++) {
			if (keep_wide && s < old_ng &&
			    state->trusted_guard_plan[s].addr == p4_trusted_plan[s].addr &&
			    state->trusted_guard_plan[s].cfg == p4_trusted_plan[s].cfg)
				continue;
			if (!p4_trusted_program(state, s, &p4_trusted_plan[s]))
				goto readback_failure;
		}
		if (keep_wide && ng < old_ng) {
			asm volatile("fence iorw, iorw" ::: "memory");
			for (s = ng; s < old_ng; s++)
				p4_pmp_clear_slot(state->pmp_slots[s]);
		}
		if (ng)
			memcpy(state->trusted_guard_plan, p4_trusted_plan,
			       ng * sizeof(p4_trusted_plan[0]));
	}
	state->trusted_guards = ng;
	if (!keep_wide) {
		struct p4_trusted_entry base_lo = { P4_MMU_USER_START >> 2, 0 };
		struct p4_trusted_entry base_hi = {
			P4_MMU_USER_END >> 2, P4_PMP_A_TOR | P4_PMP_R | P4_PMP_W | P4_PMP_X,
		};

		asm volatile("fence iorw, iorw" ::: "memory");
		state->trusted_wide = 2;
		if (!p4_trusted_program(state, base_idx, &base_lo) ||
		    !p4_trusted_program(state, base_idx + 1, &base_hi))
			goto readback_failure;
		p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots - ng - 2);
		state->pmp_table.random_state = p4_pmp_seed_for_cpu(cpu);
		now = ktime_get_mono_fast_ns();
		state->trusted_since_ns = now;
		p4_trusted_full_enter_locked(cpu, now);
	}
	bitmap_copy(state->trusted_covered, valid, P4_MMU_USER_SLOTS);
	bitmap_copy(state->trusted_ro, cow, P4_MMU_USER_SLOTS);
	bitmap_copy(state->trusted_deny, media_deny, P4_MMU_USER_SLOTS);
	state->trusted_peer_ctx = other;
	atomic_inc(&p4_trusted_activations);
	atomic_inc(&p4_trusted_ranges);
	atomic_inc(&p4_trusted_rwx_ranges);
	atomic_inc(&p4_trusted_hart_activations[cpu]);
	p4_trusted_max_range_pages = P4_MMU_USER_SLOTS;
	atomic_add(bitmap_weight(valid, P4_MMU_USER_SLOTS), &p4_trusted_pages);
	atomic_add(bitmap_weight(foreign, P4_MMU_USER_SLOTS), &p4_trusted_foreign_pages);
	atomic_add(ro, &p4_trusted_guard_installs);
	atomic_add(deny, &p4_trusted_deny_installs);
	state->trusted_ro_slots = ro;
	state->trusted_deny_slots = deny;
	p4_trusted_peak_guards = max(p4_trusted_peak_guards, ro);
	p4_trusted_peak_deny_guards = max(p4_trusted_peak_deny_guards, deny);
	if (!same_guards || !keep_wide)
		asm volatile("fence iorw, iorw; fence.i" ::: "memory");
	if (other)
		raw_spin_unlock(&other->lock);
	return true;

no_budget:
	p4_trusted_budget_needed = max(p4_trusted_budget_needed, ng + 2);
	atomic_inc(&p4_trusted_budget_fallbacks);
	goto unlock;

readback_failure:
	atomic_inc(&p4_trusted_readback_fallbacks);
	p4_pmp_clear_dyn(cpu);
unlock:
	if (other)
		raw_spin_unlock(&other->lock);
	return false;
}

static const struct p4_pmp_perm_map *
p4_trusted_filter_standard(const struct p4_cpu_state *state,
			   const struct p4_pmp_perm_map *map)
{
	return state->trusted_wide ? &p4_trusted_empty_map : map;
}
