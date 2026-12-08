// SPDX-License-Identifier: GPL-2.0-only

/*
 * Performance mode fixes the two lowest-priority TOR entries to a single
 * contiguous span of certified resident user mappings. Only genuine COW
 * pages get additional PMP entries. Outside the span access remains denied;
 * unproven or unrepresentable layouts use standard PMP.
 */
/* Scratch, used only with p4_hw_lock held. */
static const struct p4_pmp_perm_map p4_trusted_empty_map;
static struct p4_pmp_perm_map p4_t_std_map;
static struct p4_trusted_entry p4_trusted_plan[P4_PMP_DYN_MAX];
static DECLARE_BITMAP(p4_t_valid, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_file, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_zero, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_anon, P4_MMU_USER_SLOT_CAP);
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

	/* Even execute-only slots must prove user mapping provenance. */
	if (!test_bit(slot, ctx->trusted_user_bm) ||
	    !p4_slot_matches_perms_locked(slot, ctx->slot_phys[slot], perms))
		return P4_TSLOT_COW_OTHER;
	pfn = PFN_DOWN(P4_MMU_PSRAM_BASE) + ctx->slot_phys[slot];
	if (!pfn_valid(pfn))
		return P4_TSLOT_COW_OTHER;
	if (is_zero_pfn(pfn))
		return P4_TSLOT_COW_ZERO;
	page = pfn_to_page(pfn);
	folio = page_folio(page);
	if (PageReserved(page) || folio_test_slab(folio))
		return P4_TSLOT_COW_OTHER;
	if (perms & P4_PMP_W)
		return P4_TSLOT_NONE;
	if (!folio_test_anon(folio))
		return test_bit(slot, ctx->vma_write_bm) ?
			P4_TSLOT_COW_FILE : P4_TSLOT_PLAIN_FILE_RO;
	return PageAnonExclusive(page) ? P4_TSLOT_NONE : P4_TSLOT_COW_ANON;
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
	u8 napot, prev[2], method, perms;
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
					unsigned int budget,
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
		*ro += out - before;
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
	unsigned long *media_deny = p4_t_media_deny;
	unsigned long *foreign = p4_t_foreign;
	unsigned int peer, ng, ro = 0, anchors = 0, s, budget;
	u32 first, end;
	unsigned int nr = 0, old = 0, base_idx, old_ng = 0, reserved;
	unsigned int plain_file_ro_cnt = 0, cow_file_cnt = 0;
	unsigned int cow_zero_cnt = 0, cow_anon_cnt = 0, cow_other_cnt = 0;
	unsigned int perm_guard_cnt = 0, deny_guard_cnt = 0, std_slots = 0;
	unsigned int perm_cnt[8] = {};
	bool cow_only = READ_ONCE(p4_cow_only);
	bool same_guards = false;
	u8 base_perms = P4_PMP_R | P4_PMP_W | P4_PMP_X;
	u64 now;

	if (!READ_ONCE(p4_trusted_enabled) || READ_ONCE(p4_trusted_stopping) ||
	    !cpumask_empty(&p4_pending_harts) ||
	    state->pmp_nr_slots < 3)
		return false;
	if (!p4_trusted_fault_path_ready()) {
		atomic_inc(&p4_trusted_fallback_fault_path);
		return false;
	}

	/* Always leave two dynamic XIP/sigreturn entries. The
	 * low-priority TOR pair must be physically adjacent (not merely
	 * adjacent in the software list of writable PMP entries).
	 */
	base_idx = state->pmp_nr_slots - 2;
	if (base_idx < 3 ||
	    state->pmp_slots[base_idx + 1] != state->pmp_slots[base_idx] + 1)
		return false;
	/* An unexpectedly live upper entry must be withdrawn before any
	 * old guard can be changed, even when software did not own it.
	 */
	if (!state->trusted_fixed &&
	    p4_pmp_read_byte(state->pmp_slots[base_idx + 1])) {
		state->trusted_fixed = true;
		goto readback_failure;
	}
	budget = base_idx - 2;
	reserved = state->pmp_nr_slots - budget;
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
		if (other && other != owner) {
			p4_trusted_uncertified(P4_TRUSTED_PEER_LOCK);
			return false;
		}
		other = owner;
	}
	if (other && !raw_spin_trylock(&other->lock)) {
		p4_trusted_uncertified(P4_TRUSTED_PEER_LOCK);
		return false;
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

	/*
	 * The orphan-unmap helper can revoke this hart while servicing teardown.
	 * Its old guard cache is not evidence of current hardware residency.
	 */
	if (keep_wide && (!state->trusted_wide || !state->trusted_fixed ||
	    state->trusted_guards != old_ng ||
	    state->pmp_table.nr_slots != base_idx - old_ng))
		goto unlock;

	for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
		bool in_ctx = p4_pmp_perm_map_test(&ctx->perm_map, s);
		bool in_other = other && p4_pmp_perm_map_test(&other->perm_map, s);
		u32 hw, want;
		enum p4_trusted_slot_class cls_ctx;
		u8 ctx_perms;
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
		if (!in_ctx) {
			__set_bit(s, foreign);
			continue;
		}
		ctx_perms = p4_pmp_perm_map_get(&ctx->perm_map, s);
		if (!ctx_perms || !test_bit(s, ctx->trusted_user_bm) ||
		    !p4_slot_matches_perms_locked(s, ctx->slot_phys[s], ctx_perms)) {
			atomic_inc(&p4_trusted_fixed_unclassified_fallbacks);
			goto unlock;
		}
		cls_ctx = p4_trusted_classify_slot(ctx, s);
		need_cow = cls_ctx >= P4_TSLOT_COW_ZERO;
		if (need_cow && test_bit(s, p4_hw_installed_writable)) {
			p4_trusted_uncertified(P4_TRUSTED_COW_WRITABLE);
			goto unlock;
		}
		__set_bit(s, valid);
		perm_cnt[ctx_perms & 7U]++;
		if (need_cow) {
			__set_bit(s, cow);
			if (cls_ctx == P4_TSLOT_COW_FILE) {
				if (!cow_file_cnt++)
					bitmap_zero(cow_file_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_file_bm);
			} else if (cls_ctx == P4_TSLOT_COW_ZERO) {
				if (!cow_zero_cnt++)
					bitmap_zero(cow_zero_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_zero_bm);
			} else if (cls_ctx == P4_TSLOT_COW_ANON) {
				if (!cow_anon_cnt++)
					bitmap_zero(cow_anon_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_anon_bm);
			} else {
				cow_other_cnt++;
			}
		} else if (cls_ctx == P4_TSLOT_PLAIN_FILE_RO) {
			plain_file_ro_cnt++;
		}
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

	/*
	 * Unified hybrid PMP+MMU planner:
	 * - OFF (!cow_only): base_perms = most frequent valid perm; every differing
	 *   valid slot gets an exact permission guard (strict per-page RO/NX/COW).
	 * - ON (cow_only): base_perms = RWX; genuine COW slots retain RX write-guards.
	 * - Both modes: verified empty MSPI MMU holes inside [first, end) need no
	 *   PMP DENY guard; kernel_va_bm, media_deny, foreign peer slots, and
	 *   unverified holes receive explicit DENY (0) guards.
	 */
	if (bitmap_intersects(valid, media_deny, P4_MMU_USER_SLOTS) ||
	    bitmap_intersects(valid, foreign, P4_MMU_USER_SLOTS) ||
	    bitmap_intersects(valid, p4_kernel_va_bm, P4_MMU_USER_SLOTS)) {
		atomic_inc(&p4_trusted_fixed_unclassified_fallbacks);
		goto unlock;
	}
	first = find_first_bit(valid, P4_MMU_USER_SLOTS);
	if (first == P4_MMU_USER_SLOTS) {
		atomic_inc(&p4_trusted_fixed_empty_fallbacks);
		goto unlock;
	}
	end = find_last_bit(valid, P4_MMU_USER_SLOTS) + 1;

	if (!cow_only) {
		unsigned int best_cnt = 0, p;

		base_perms = 0;
		for (p = 1; p < 8; p++) {
			if (perm_cnt[p] > best_cnt) {
				best_cnt = perm_cnt[p];
				base_perms = (u8)p;
			}
		}
		if (!base_perms) {
			atomic_inc(&p4_trusted_fixed_empty_fallbacks);
			goto unlock;
		}
	}

	for (s = first; s < end;) {
		bool need_guard = false;
		u8 gperm = 0;

		if (test_bit(s, valid)) {
			if (cow_only) {
				if (test_bit(s, cow)) {
					need_guard = true;
					gperm = P4_PMP_R | P4_PMP_X;
				}
			} else {
				u8 p = p4_pmp_perm_map_get(&ctx->perm_map, s);

				if (p != base_perms) {
					need_guard = true;
					gperm = p;
					perm_guard_cnt++;
				}
			}
		} else {
			need_guard = true;
			gperm = 0;
			deny_guard_cnt++;
		}

		if (!need_guard) {
			s++;
			continue;
		}

		if (nr && p4_trusted_runs[nr - 1].end == s &&
		    p4_trusted_runs[nr - 1].perms == gperm) {
			struct p4_trusted_run *r = &p4_trusted_runs[nr - 1];

			old -= r->napot ?: 2;
			r->end = s + 1;
			r->napot = p4_trusted_napot_count(r->first, r->end);
			old += r->napot ?: 2;
		} else {
			struct p4_trusted_run *r = &p4_trusted_runs[nr++];

			*r = (struct p4_trusted_run) {
				.first = s, .end = s + 1,
				.napot = p4_trusted_napot_count(s, s + 1),
				.perms = gperm,
			};
			old += r->napot ?: 2;
		}
		s++;
	}
	ng = p4_trusted_plan_runs(nr, budget, &ro, &anchors);
	p4_trusted_paired_plans++;
	p4_trusted_paired_saved += old - ng;
	if (old > budget) {
		p4_trusted_paired_old_fails++;
		if (ng <= budget)
			p4_trusted_paired_rescued++;
	}
	if (ng > budget) {
		struct p4_trusted_sample row = {
			.old = old + reserved, .packed = ng + reserved, .budget = budget + reserved,
			.ro = ro, .anchors = anchors,
		};

		p4_trusted_record_sample(cpu, row, media_deny, cow, valid);
		goto no_budget;
	}
	for (s = 0; s < ng; s++) {
		if ((p4_trusted_plan[s].cfg & P4_PMP_A_MASK) == P4_PMP_A_TOR &&
		    (!s || state->pmp_slots[s] != state->pmp_slots[s - 1] + 1))
			goto no_budget;
	}

	memset(&p4_t_std_map, 0, sizeof(p4_t_std_map));
	for_each_set_bit(s, valid, P4_MMU_USER_SLOTS)
		p4_pmp_perm_map_set(&p4_t_std_map, s, true,
				    p4_pmp_perm_map_get(&ctx->perm_map, s));
	for (s = first; s < end;) {
		struct p4_pmp_range rng;

		s = find_next_bit(valid, end, s);
		if (s >= end)
			break;
		if (p4_pmp_select_range(&p4_t_std_map, P4_MMU_USER_START,
					P4_MMU_USER_SLOTS, PAGE_SHIFT, s, &rng)) {
			std_slots++;
			s = rng.start_slot + rng.nr_slots;
		} else {
			s++;
		}
	}
	if (!cow_only && ng + 2U >= std_slots) {
		atomic_inc(&p4_trusted_fallback_not_worth);
		goto unlock;
	}

	same_guards = keep_wide && ng == old_ng &&
		      (!ng || !memcmp(state->trusted_guard_plan, p4_trusted_plan,
				      ng * sizeof(p4_trusted_plan[0])));
	if (state->trusted_fixed &&
	    (!same_guards || first != state->trusted_fixed_first ||
	     end != state->trusted_fixed_end ||
	     base_perms != state->trusted_fixed_base_perms))
		p4_trusted_fixed_disarm(cpu);

	if (keep_wide && !same_guards && ng != old_ng) {
		/* Clear dynamic XIP/sigreturn slots if guard count shifted. */
		for (s = old_ng; s < base_idx; s++)
			p4_pmp_clear_slot(state->pmp_slots[s]);
		p4_pmp_table_reset(&state->pmp_table, base_idx - ng);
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
			atomic_inc(&p4_trusted_fixed_guard_writes);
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
	if (state->trusted_fixed) {
		atomic_inc(&p4_trusted_fixed_retained);
	} else {
		const struct p4_trusted_entry lower = {
			(P4_MMU_USER_START + (first << PAGE_SHIFT)) >> 2, 0,
		};
		const struct p4_trusted_entry upper = {
			(P4_MMU_USER_START + (end << PAGE_SHIFT)) >> 2,
			P4_PMP_A_TOR | base_perms,
		};

		/*
		 * Re-read the complete overlapping protection, even guards
		 * skipped by the update because their encoding did not change.
		 */
		if (p4_pmp_read_byte(state->pmp_slots[base_idx + 1])) {
			state->trusted_fixed = true;
			goto readback_failure;
		}
		for (s = 0; s < ng; s++) {
			unsigned int csr = state->pmp_slots[s];

			if (p4_read_pmpaddr(csr) != p4_trusted_plan[s].addr ||
			    p4_pmp_read_byte(csr) != p4_trusted_plan[s].cfg)
				goto readback_failure;
		}
		/* Arm the umbrella only after all protection is verified. */
		asm volatile("fence iorw, iorw; fence.i" ::: "memory");
		if (!p4_trusted_program(state, base_idx, &lower))
			goto readback_failure;
		state->trusted_fixed = true;
		state->trusted_fixed_base_perms = base_perms;
		if (!p4_trusted_program(state, base_idx + 1, &upper))
			goto readback_failure;
		state->trusted_fixed_first = first;
		state->trusted_fixed_end = end;
		atomic_inc(&p4_trusted_fixed_arms);
	}
	if (!keep_wide) {
		asm volatile("fence iorw, iorw" ::: "memory");
		state->trusted_wide = 1;
		p4_pmp_table_reset(&state->pmp_table, base_idx - ng);
		state->pmp_table.random_state = p4_pmp_seed_for_cpu(cpu);
		now = ktime_get_mono_fast_ns();
		state->trusted_since_ns = now;
		p4_trusted_full_enter_locked(cpu, now);
	}
	bitmap_copy(state->trusted_covered, valid, P4_MMU_USER_SLOTS);
	bitmap_copy(state->trusted_ro, cow, P4_MMU_USER_SLOTS);
	bitmap_fill(state->trusted_deny, P4_MMU_USER_SLOTS);
	bitmap_andnot(state->trusted_deny, state->trusted_deny, valid, P4_MMU_USER_SLOTS);
	memset(state->trusted_slot_perms, 0, P4_MMU_USER_SLOTS);
	for_each_set_bit(s, valid, P4_MMU_USER_SLOTS) {
		state->trusted_slot_perms[s] = cow_only ?
			(test_bit(s, cow) ? (P4_PMP_R | P4_PMP_X) :
					    (P4_PMP_R | P4_PMP_W | P4_PMP_X)) :
			p4_pmp_perm_map_get(&ctx->perm_map, s);
	}
	state->trusted_peer_ctx = other;
	atomic_inc(&p4_trusted_activations);
	atomic_inc(&p4_trusted_ranges);
	atomic_inc(&p4_trusted_rwx_ranges);
	atomic_inc(&p4_trusted_hart_activations[cpu]);
	p4_trusted_max_range_pages = max(p4_trusted_max_range_pages, end - first);
	atomic_add(bitmap_weight(valid, P4_MMU_USER_SLOTS), &p4_trusted_pages);
	atomic_add(bitmap_weight(foreign, P4_MMU_USER_SLOTS), &p4_trusted_foreign_pages);
	atomic_add(ro, &p4_trusted_guard_installs);
	atomic_add(deny_guard_cnt, &p4_trusted_deny_installs);
	atomic_add(perm_guard_cnt, &p4_trusted_perm_guards);
	if (std_slots > ng + 2U) {
		u32 freed = std_slots - (ng + 2U);

		p4_trusted_freed_slots_samples++;
		p4_trusted_freed_slots_sum += freed;
		p4_trusted_freed_slots_max = max(p4_trusted_freed_slots_max, freed);
	}
	state->trusted_ro_slots = ro;
	state->trusted_deny_slots = deny_guard_cnt;
	p4_trusted_peak_guards = max(p4_trusted_peak_guards, ro);
	p4_trusted_peak_deny_guards = max(p4_trusted_peak_deny_guards, deny_guard_cnt);
	if (!same_guards || !keep_wide)
		asm volatile("fence iorw, iorw; fence.i" ::: "memory");
	if (other)
		raw_spin_unlock(&other->lock);
	return true;

no_budget:
	p4_trusted_budget_needed = max(p4_trusted_budget_needed, ng + reserved);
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
