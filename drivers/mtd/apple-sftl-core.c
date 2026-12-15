// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple VFL/SwissPPNFTL recovery for the measured 16 GB and 64 GB PPN layouts,
 * and append for the 64 GB layout.
 *
 * Format and replay rules are ported from Orchard's P105 Python reference
 * (ftl_map.py, ftl_load.py, ftl_log.py and ftl_append.py). It was checked
 * against native iOS logical reads. This code contains no captured firmware
 * or device data. Unsupported formats fail before a block device is created.
 */
#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/rbtree.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "apple-sftl.h"
#include "apple-sftl-vfl.h"
#include "apple-sftl-reclaim.h"
#include "apple-sftl-account.h"

/* Array bounds: the largest supported package. */
#define SFTL_MAX_BLOCKS	2088U
#define SFTL_MAX_SUBBLOCKS 2086U
#define SFTL_MAX_LANES	16U
#define SFTL_MAX_VFL_PAGES 128U
#define SFTL_MAX_PROVIDER (SFTL_MAX_SUBBLOCKS * 8192U)
#define SFTL_UNMAPPED	U32_MAX
#define SFTL_SEQUENCE	GENMASK_ULL(47, 0)
#define SFTL_MAX_CONTEXTS 16U
#define SFTL_META	16U
#define SFTL_CHUNK	4096U
#define SFTL_PAD	0xffff0000U
#define SFTL_TRIM	0xffff0001U
/* cxtSaveSB serializes the role in byte zero of each 8-byte block entry. */
enum sftl_block_role {
	SFTL_CLEAN_FREE = 1,
	SFTL_CLOSED_DATA = 3,
	SFTL_OPEN_DATA = 4,
	SFTL_CONTEXT = 7,
	SFTL_DIRTY_FREE = 9,
};

#define SFTL_FOOTER_CHUNKS 32U
#define SFTL_FAIL_MAX 8U	/* program failures per session before the writer stops */
#define SFTL_RETRY 1		/* the block was given up: offer the page again */
#define SFTL_CLAIM_TIMEOUT (500U * HZ)
#define SFTL_GC_VICTIMS 4U	/* partly live blocks one compaction moves at most */
#define SFTL_FOOTER_BYTES (SFTL_FOOTER_CHUNKS * SFTL_CHUNK)
#define SFTL_GC_MAP_BYTES (8U * 1024 * 1024) /* per map, on the measured 512 MiB P105 */

/*
 * One measured package and the storage format on it. A lane is one CAU of
 * one bus, lane = cau * 2 + bus. A superblock is the same physical block in
 * every lane that the VFL lists for the FTL; its addresses step through the
 * lanes in order, four logical pages per physical page.
 */
struct sftl_geometry {
	u16 buses, caus, lanes;
	u16 blocks;		/* physical blocks per CAU */
	u16 pages;		/* MLC pages per block */
	u16 subblocks;		/* FTL superblocks, VFL header +12 and +14 */
	u16 vfl_pages;		/* SLC pages in one VFL bank member */
	u16 vfl_first;		/* lowest physical block of a VFL member */
	u16 bootstrap[2];	/* blocks whose page zero can seed the member list */
	u16 nr_bootstrap;
	u16 map_batch;		/* native map records are a multiple of this */
	u32 disk_pages;		/* logical pages exported as the disk */
	u32 lpages;		/* logical pages including the hidden tail */
	bool writer;		/* append, reclamation and checkpoints are modelled */
	bool fenced_write;	/* block writes require a validated Linux LwVM partition fence */
	bool summary_sequences;	/* a summary may consume one sequence per chunk */
	bool degrade_remnants;	/* a context block with an unknown base only blocks writes */
	bool hidden_tail_type2;	/* iOS 9 writes the hidden tail as type 2, flag 1 */
	u8 lpp;			/* 4 KiB logical pages per physical page: 4 (16 KiB), 2 (8 KiB) */
	bool reused_names;	/* a named older context block may hold newer user data */
	bool moved_epochs;	/* GC-moved (flag 1) data after a checkpoint keeps its user epoch */
	bool older_epoch_subtype1;	/* type 1, flag 1 after the checkpoint may keep an
					 * older user epoch. 16 GB only until confirmed on
					 * the device: it is read-only, while a 64 GB
					 * checkpoint would persist a wrong acceptance.
					 */
	bool equal_sequences;	/* replay a record that repeats the previous sequence */
	bool blank_dirty_first;	/* take a blank dirty-free block before a clean one:
				 * only where a device has shown iOS replay Linux
				 * data from a block its context lists as dirty-free
				 */
	u8 footer_chunks;	/* width of the summary Linux closes a block with,
				 * in 4 KiB chunks; 0 means SFTL_FOOTER_CHUNKS
				 */
	/*
	 * A torn page iOS left in an open block stays where it is: 12H321's
	 * replay (s_cxt_replay_streams, 0x80dcf8c8) keeps the records before
	 * it, never appends to the block and moves nothing; the block is
	 * reclaimed once it holds no valid page (0x80dd65e4).
	 */
	bool torn_in_place;
	/*
	 * A block the selected table saves as context may hold user data:
	 * 12H321 types superblocks from their own pages (s_cxt_scan_diff,
	 * 0x80dd010c), erases the context sites the loaded base does not
	 * name at boot and reuses them for data.
	 */
	bool stale_context_role;
	/*
	 * 12H321's block scan (s_btoc_read, 0x80dcf0f8) takes a journal
	 * record by its type and LBA alone: type 1 or 2, an LBA below the
	 * logical page count or a token. The subtype and the user word are
	 * not looked at; the user word only feeds the block's statistics.
	 */
	bool type_lba_records;
	/*
	 * One VFL bank may be blank on every copy. 12H321's format erases
	 * both banks and writes one; the other stays blank until the first
	 * wrap (_copyVFLCxtToOtherPair, 0x80de4b68), which erases it again
	 * before copying. _ppnvflOpen (0x80de2274) then takes the bank whose
	 * page 0 is a header, with no rewrite flag. Linux's bank rotation
	 * models 13G36 and stays off on such a layout.
	 */
	bool blank_vfl_bank;
	/*
	 * A newest context generation that stops short of the whole map is a
	 * save cut by a power loss: 12H321 tries it first, fails it ("tree not
	 * fully loaded", s_cxt_load 0x80dd0814), takes the previous one and
	 * erases the cut site at boot (0x80dd07ac). The writer erases it
	 * before its first write; without this an incomplete save is read-only.
	 */
	bool torn_context_loses;
	/*
	 * A save's and a reclaim's checks reload the media targeted
	 * (sftl_reload()): what this writer has proven since a full load is
	 * not read again. Other layouts keep the full reload.
	 */
	bool targeted_reload;
	/*
	 * A summary's pad and TRIM runs below the selected checkpoint change
	 * nothing in a replay (s_cxt_replay_streams, 0x80dcf8c8), so a closed
	 * block holding them is retired like one holding only stale data.
	 */
	bool retire_tokens;
	/* The checkpoint policy of the FTL on the media, where the provider
	 * brings none: no board names, only what the layout's FTL writes.
	 */
	const struct apple_sftl_checkpoint_ops *checkpoint;
	/* One-site layouts: compact partly live blocks while no more than
	 * this many blocks are free besides the save site (sftl_collect).
	 */
	u8 gc_reserve;
	/*
	 * One-site layouts whose FTL reserves a second site for each save:
	 * its cxtSave (s_cxt_alloc_sbs) holds sites until its worst-case
	 * context fits, and the base names them all, though the save fills
	 * only the first. A save here names a blank spare after its site.
	 */
	bool spare_site;
	/* The FTL on the media replays the TRIM records Linux writes, and a
	 * device has booted it after some: discard is offered by default.
	 */
	bool native_trim;
};

/* 64 GB Hynix PPN with 13G36 (iOS 9.3.5) on the media. */
static const struct sftl_geometry sftl_64gb = {
	.buses = 2, .caus = 8, .lanes = 16, .blocks = 2088, .pages = 128,
	.subblocks = 2086, .vfl_pages = 64, .vfl_first = 2056,
	.bootstrap = { 2087 }, .nr_bootstrap = 1,
	.map_batch = APPLE_SFTL_NATIVE_MAP_BATCH,
	.disk_pages = 15625000, .lpages = 15625016, .writer = true,
	.fenced_write = true, .lpp = 4,
	/*
	 * 13G36 keeps 12H321's context format, save and boot (s_cxt_load
	 * 0x8108dca0, cxtSaveSB 0x8108e7e4), so the iPhone 5's facts below
	 * hold here too, with blank_vfl_bank left off: Linux's bank
	 * rotation models 13G36.
	 */
	.reused_names = true,
	.torn_in_place = true,
	.stale_context_role = true,
	.type_lba_records = true,
	.torn_context_loses = true,
	.retire_tokens = true,
	.checkpoint = &apple_sftl_12h321_checkpoint_ops,
	/* 13G36's floor, as 12H321's: the context plus six superblocks. */
	.gc_reserve = 6,
	/* Its worst-case context needs two 16 KiB sites on this geometry. */
	.spare_site = true,
};

/*
 * 16 GB Hynix PPN with 12H321 (iOS 8.4.1) on the media, as Cascadia
 * measured it: two CAUs per bus, 1064 blocks of 256 pages, banks in the
 * order (bus 0, cau 0), (bus 1, cau 0), (bus 0, cau 1), (bus 1, cau 1),
 * 1055 superblocks of 4096 slots, the VFL in blocks 1062 and 1063 of every
 * bank, 3906250 exported and 16 hidden logical pages. A context has at
 * least 32 range records, rounded up to a multiple of 16, and a summary of
 * 4 or 8 chunks may count its own chunks in its sequence span.
 */
static const struct sftl_geometry sftl_16gb = {
	.buses = 2, .caus = 2, .lanes = 4, .blocks = 1064, .pages = 256,
	.subblocks = 1055, .vfl_pages = 128, .vfl_first = 1062,
	.bootstrap = { 1063, 1062 }, .nr_bootstrap = 2,
	.map_batch = 16,
	.disk_pages = 3906250, .lpages = 3906266, .summary_sequences = true,
	.degrade_remnants = true, .hidden_tail_type2 = true, .lpp = 4,
	.older_epoch_subtype1 = true,
};

/*
 * 32 GB Hynix PPN 1.6 with 13G37 (iOS 9.3.6) on the media, an iPad3,3, as
 * measured read-only on 2026-12-02: four packages of two CAUs, eight lanes
 * (lane = bus + 2 * (2 * CE + CAU)), 2048 blocks of 256 pages of 8 KiB, so two
 * logical pages per physical page. 2032 superblocks; the VFL in block 2041 of
 * every lane (group 0 lanes 0-3, group 1 lanes 4-7); the native context
 * sections round to whole 2-record pages; 64-record map batches; 7812500
 * exported and 16 hidden logical pages; footers of 2-10 chunks. iOS names the
 * previous context block after a checkpoint and may already have reused it for
 * user data. Its garbage collector also moves user data after a checkpoint
 * (kind 1, flag 1) and the moved pages keep their original user epoch, as a
 * relocation does: seen on 2026-12-02 after a 2.8 GB write (block 1747, epoch
 * 0x15ec at sequence 0x18bc7362). Reads only: no writer, reclamation or VFL
 * rotation.
 */
static const struct sftl_geometry sftl_32gb = {
	.buses = 2, .caus = 4, .lanes = 8, .blocks = 2048, .pages = 256,
	.subblocks = 2032, .vfl_pages = 128, .vfl_first = 2032,
	.bootstrap = { 2041 }, .nr_bootstrap = 1,
	.map_batch = APPLE_SFTL_NATIVE_MAP_BATCH,
	.disk_pages = 7812500, .lpages = 7812516, .hidden_tail_type2 = true,
	.degrade_remnants = true, .lpp = 2, .reused_names = true, .moved_epochs = true,
};

/*
 * 64 GB PPN 1.3 with 12H321 (iOS 8.4.1) on the media, an iPad3,3, measured
 * read-only: four packages of four CAUs (CE0 and CE1 on both buses), 16 lanes
 * (lane = bus + 2 * (4 * CE + CAU)), 2064 blocks of 256 pages of 8 KiB (two
 * 4 KiB logical pages per physical page). 2057 superblocks; the VFL in block
 * 2061 of lanes 0-7 (group 0 lanes 0-3, group 1 lanes 4-7, 128 SLC pages);
 * 15625000 exported and 16 hidden logical pages. The shared writer appends
 * and reuses blank blocks here as on the 16 KiB layout (linux#167: round
 * trips between iOS 8.4.1 and Linux on a 64 GB iPad3,3).
 */
static const struct sftl_geometry sftl_64gb_8k = {
	.buses = 2, .caus = 8, .lanes = 16, .blocks = 2064, .pages = 256,
	.subblocks = 2057, .vfl_pages = 128, .vfl_first = 2057,
	.bootstrap = { 2061 }, .nr_bootstrap = 1,
	.map_batch = APPLE_SFTL_64GB_8K_MAP_BATCH,
	.disk_pages = 15625000, .lpages = 15625016,
	.writer = true,
	.fenced_write = true,
	/* linux#167: 12H321 took seven such blocks back on a j2a, data intact */
	.blank_dirty_first = true,
	.summary_sequences = true, .degrade_remnants = true,
	.hidden_tail_type2 = true, .lpp = 2,
	.reused_names = true, .moved_epochs = true,
	.older_epoch_subtype1 = true,
};

/*
 * iPhone 5 (N42) 16 GB SanDisk PPN, 12H321 (iOS 8.4.1) on the media: the
 * P105 16 GB layout (same 12H321 FTL) with 1056 instead of 1064 blocks per
 * CAU, as measured on the device: 2 buses of 2 CAUs (4 lanes), 256 MLC and
 * 128 SLC pages a block, 1046 superblocks of 4096 slots (VFL header +12 and
 * +14), an 8-block BFN area in 1046..1053 (effaceable storage, NVRAM,
 * syscfg, firmware), the VFL in blocks 1054 and 1055, 3906250 exported and
 * 16 hidden logical pages, map batches of 16, summaries of 4 to 16 chunks.
 * The loader still checks the superblock count, the VFL members and the
 * context cursor against the media and refuses on a mismatch. The shared
 * writer appends here behind the LwVM fence. The write facts are linux#69's,
 * whose own writer appended and closed blocks on this layout that iOS 8.4.1
 * read back, through several installs on an iPhone 5.
 */
static const struct sftl_geometry sftl_16gb_n42 = {
	.lpp = 4,
	.buses = 2, .caus = 2, .lanes = 4, .blocks = 1056, .pages = 256,
	.subblocks = 1046, .vfl_pages = 128, .vfl_first = APPLE_SFTL_N42_VFL_FIRST,
	.bootstrap = { 1055, 1054 }, .nr_bootstrap = 2,
	.map_batch = 16,
	.disk_pages = 3906250, .lpages = 3906266,
	.writer = true,
	.fenced_write = true,
	.summary_sequences = true,
	.equal_sequences = true,
	/* 12H321 closes these 4096-slot blocks with 4 to 16 chunks */
	.footer_chunks = 16,
	.torn_in_place = true,
	.stale_context_role = true,
	.type_lba_records = true,
	.blank_vfl_bank = true,
	/*
	 * 12H321 types every superblock from its own first and last pages at
	 * boot (s_cxt_scan_diff, 0x80dd010c), not from the saved role, and its
	 * allocator takes types 1, 2 and 9 alike, erasing 2 and 9 before use
	 * (s_sb_alloc, 0x80dd5e88). linux#69's writer reused only erased blank
	 * dirty-free blocks on an iPhone 5 through several installs that iOS
	 * 8.4.1 booted after; linux#167 showed the same FTL on a j2a.
	 */
	.blank_dirty_first = true,
	.torn_context_loses = true,
	.targeted_reload = true,
	.retire_tokens = true,
	/* One-site saves as 12H321's cxtSave (0x80dd10e0) writes them. */
	.checkpoint = &apple_sftl_12h321_checkpoint_ops,
	/* 12H321's floor: (C + 6) superblocks beyond the request, C = 1 the
	 * context (s_gc_make_write_space 0x80dd381c); the save site is C.
	 */
	.gc_reserve = 6,
	/*
	 * 12H321 writes a TRIM as one type-2 record with LBA 0xffff0001 and
	 * a payload of a count and (start, length) ranges (0x80dd79ac), and
	 * its replay applies such a record by its first chunk alone
	 * (s_cxt_replay_streams 0x80dcf8c8). Linux writes one range and pads
	 * the rest of the page, byte for byte as linux#69 did. iOS 8.4.1
	 * booted on an iPhone 5 after linux#69 had trimmed blocks that its
	 * saved context still mapped (2026-12-04), and after this writer's
	 * fstrim with no save after it (2026-12-09).
	 */
	.native_trim = true,
};

static const struct sftl_geometry *const sftl_geometries[] = {
	&sftl_64gb,
	&sftl_16gb,
	&sftl_32gb,
	&sftl_64gb_8k,
	&sftl_16gb_n42,
};

struct sftl_run {
	struct rb_node node;
	struct sftl_run *retired_next;
	u32 start, end, provider;
};

/* stamp packs the native 48-bit sequence with its flags and record type. */
struct sftl_record {
	u64 stamp;
	u32 key, address;
};

struct sftl_records {
	struct sftl_record *items;
	u32 count, capacity;
};

struct apple_sftl {
	struct apple_ppn *ppn;
	const struct sftl_geometry *profile;	/* the table entry the provider matched */
	const struct sftl_geometry *geo;	/* &medium below */
	/* The layout as this medium has it: the profile, with the superblock
	 * count of its own VFL header (sftl_vfl_load_refs).
	 */
	struct sftl_geometry medium;
	struct apple_sftl_vfl_source vfl_source;
	bool vfl_degraded, context_degraded, native_context;
	u8 roles[SFTL_MAX_SUBBLOCKS], block_flags[SFTL_MAX_SUBBLOCKS];
	u16 wear[SFTL_MAX_SUBBLOCKS];
	struct rb_root runs;
	struct sftl_records context;
	struct apple_sftl_user_seq *closed_user_seq;
	u32 nr_runs;
	u16 lanes[SFTL_MAX_BLOCKS];
	DECLARE_BITMAP(reserved, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(vfl_reserved, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(unknown_lane_flags, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(checkpoint_used, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(old_closed, SFTL_MAX_BLOCKS);
	/* Journal trims newer than the selected checkpoint still affect replay. */
	DECLARE_BITMAP(trim_pinned, SFTL_MAX_BLOCKS);
	u64 checkpoint_start;
	u64 checkpoint_sequence, sequence, journal_sequence;
	DECLARE_BITMAP(candidates, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(fallback_occupied, SFTL_MAX_SUBBLOCKS);
	DECLARE_BITMAP(used, SFTL_MAX_BLOCKS);
	u32 *live_refs;
	bool live_refs_valid;
	u32 next_candidate, append_block, append_position, append_capacity, spare;
	const struct apple_sftl_checkpoint_ops *checkpoint_ops;
	void *checkpoint_priv;
	u32 footer_runs;
	u64 append_base;
	u8 *footer;
	bool writer_prepared;
	u8 *page;
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 lpp, psize, osize;	/* from the geometry: chunks, data and OOB bytes per page */
	/* Blocks given up after a failed program in this session. Their live
	 * data moves to the append point; they are never programmed again.
	 */
	DECLARE_BITMAP(abandoned, SFTL_MAX_BLOCKS);
	/* Open blocks whose last programmed page did not read back at load.
	 * torn_after holds the sequence before each such page; its four
	 * sequences may be missing from the journal.
	 */
	DECLARE_BITMAP(torn, SFTL_MAX_BLOCKS);
	u64 torn_after[SFTL_FAIL_MAX];
	u32 nr_torn;
	u32 failures;
	bool evacuate;
	u8 *stage, *move;	/* the page being appended, a page being moved */
	u8 stage_oob[APPLE_PPN_OOB_SIZE], move_oob[APPLE_PPN_OOB_SIZE];
	struct mutex lock; /* serializes reads and the shared page buffer */
	bool failed;
	u32 nr_equal;	/* journal records that repeated the previous sequence */
	/* One-site saves (checkpoint_ops->prepare_save). Since the selected
	 * checkpoint: blocks the writer opened, blocks it erased and verified.
	 */
	DECLARE_BITMAP(written, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(erased, SFTL_MAX_BLOCKS);
	/* Sites of a newer, incomplete generation (torn_context_loses), and
	 * the sequences its records took.
	 */
	DECLARE_BITMAP(torn_sites, SFTL_MAX_BLOCKS);
	u64 torn_first, torn_last;
	/* Retired blocks whose records this session could not account for. */
	DECLARE_BITMAP(unverified, SFTL_MAX_BLOCKS);
	/* Blocks whose first page the package reports retired (45): the scan
	 * passes over them and the writer never erases or programs them.
	 */
	DECLARE_BITMAP(package_retired, SFTL_MAX_BLOCKS);
	/* Blocks with a page the package wants rewritten (42); the writer
	 * moves their live pages out (sftl_refresh_move()).
	 */
	DECLARE_BITMAP(refresh_due, SFTL_MAX_BLOCKS);
	/* Erased and verified by this writer, not programmed since: where the
	 * provider reads clean by status, only these take a first program.
	 */
	DECLARE_BITMAP(wiped, SFTL_MAX_BLOCKS);
	u32 refresh_moved;
	u32 site;	/* a verified blank site held for the next save, or U32_MAX */
	/* A second blank site the next save names and leaves unused, as 13G36
	 * reserves two (sftl_hold_spare), or U32_MAX.
	 */
	u32 site_spare;
	/* The selected base's other name when it names two, or U32_MAX. */
	u32 base_spare;
	u32 saves, reclaimed;
	int refused_err;	/* why the last save was refused before a program, or 0 */
	/* Compaction (sftl_collect): the victim being moved, and totals. */
	DECLARE_BITMAP(gc, SFTL_MAX_BLOCKS);
	bool collecting;
	u32 gc_victims, gc_moved;
	/* The physical page now in page and oob (address / lpp), or U32_MAX.
	 * Cleared by every provider call that changes or reuses them.
	 */
	u32 cached_page;
	u32 media_reads;	/* pages this instance read from the provider */
	/*
	 * What the media holds, as far as this writer has proven it, for the
	 * targeted reload of sftl_reload(): each block's head as the load's
	 * scan classifies it, the OOB of its last page, and how many pages
	 * from position zero may be programmed (every later one is blank).
	 * A full load seeds it; only this writer's verified programs and
	 * erases change it. Anything uncertain clears known, and every later
	 * reload is a full one again.
	 */
	bool known;
	u8 *known_heads;	/* SFTL_META bytes a block */
	u8 *known_tails;	/* osize bytes a block */
	u16 *known_filled;	/* SFTL_FILL_UNKNOWN: read the media */
	DECLARE_BITMAP(known_blank_head, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(known_tail, SFTL_MAX_BLOCKS);
	/* A targeted reload's source: the live writer whose knowledge it uses. */
	const struct apple_sftl *warm;
	/* Pages read ahead in one read_pages command (sftl_prefetch()). A
	 * targeted reload borrows its writer's.
	 */
	struct sftl_prefetch *prefetch;
	bool prefetch_borrowed;
};

#define SFTL_FILL_UNKNOWN U16_MAX

/*
 * Read-ahead for loops over many pages, when the provider reads several
 * pages in one command (read_pages: both buses at once, the PPN sequencer
 * and CDMA on the iPhone 5). Only a row read cleanly is kept: every other
 * row is read again by the single-page path when its turn comes, so its
 * outcome is read_page's. A page is taken once; every program and erase
 * drops them all.
 */
#define SFTL_PREFETCH 32U

struct sftl_prefetch {
	struct apple_ppn_read rows[SFTL_PREFETCH];
	u32 physical[SFTL_PREFETCH];	/* address / lpp, or U32_MAX: none */
	u8 oob[SFTL_PREFETCH][APPLE_PPN_OOB_SIZE];
	u8 *data[SFTL_PREFETCH];
	u32 commands, pages;		/* read_pages commands and pages they kept */
};

static u32 sftl_stride(const struct apple_sftl *sftl)
{
	return sftl->geo->lanes * sftl->geo->pages * sftl->lpp;
}

/* The summary Linux writes: always whole pages at the end of the block. */
static u32 sftl_footer_chunks(const struct apple_sftl *sftl)
{
	return sftl->geo->footer_chunks ?: SFTL_FOOTER_CHUNKS;
}

static u32 sftl_provider(const struct apple_sftl *sftl)
{
	return sftl->geo->subblocks * sftl_stride(sftl);
}

/* Count logical map references, independently of writer reservations and
 * saved-generation ownership. A false validity bit conservatively protects
 * every block from allocation.
 */
static void sftl_change_live_refs(struct apple_sftl *sftl, u32 address,
				  u32 length, bool add)
{
	u32 stride = sftl_stride(sftl);

	if (!sftl->live_refs || !sftl->live_refs_valid || address == SFTL_UNMAPPED)
		return;
	while (length) {
		u32 block = address / stride;
		u32 count = min(length, stride - address % stride);
		u32 refs;

		if ((add && check_add_overflow(sftl->live_refs[block], count, &refs)) ||
		    (!add && sftl->live_refs[block] < count)) {
			sftl->live_refs_valid = false;
			return;
		}
		sftl->live_refs[block] = add ? refs : sftl->live_refs[block] - count;
		address += count;
		length -= count;
	}
}

static void sftl_rebuild_live_refs(struct apple_sftl *sftl)
{
	struct rb_node *node;

	if (!sftl->live_refs) {
		sftl->live_refs_valid = false;
		return;
	}
	memset(sftl->live_refs, 0,
	       array_size(sftl->geo->blocks, sizeof(*sftl->live_refs)));
	sftl->live_refs_valid = true;
	for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
		const struct sftl_run *run = rb_entry(node, struct sftl_run, node);

		sftl_change_live_refs(sftl, run->provider, run->end - run->start, true);
		if (!sftl->live_refs_valid)
			return;
	}
}

static bool sftl_block_has_live_mapping(const struct apple_sftl *sftl, u32 block)
{
	return !sftl->live_refs || !sftl->live_refs_valid || sftl->live_refs[block];
}

/* Logical page slots in a block written on the given lanes. */
static u32 sftl_slots(const struct apple_sftl *sftl, u16 lanes)
{
	return hweight16(lanes) * sftl->geo->pages * sftl->lpp;
}

static u64 sftl_sequence(const u8 *meta)
{
	return get_unaligned_le64(meta) >> 16;
}

static u64 sftl_stamp(const u8 *meta)
{
	return sftl_sequence(meta) | (u64)meta[1] << 48 | (u64)meta[0] << 56;
}

static unsigned int sftl_kind(const struct sftl_record *record)
{
	return record->stamp >> 56;
}

static unsigned int sftl_flags(const struct sftl_record *record)
{
	return (record->stamp >> 48) & 0xff;
}

static bool sftl_erased(const void *data, size_t size)
{
	return !memchr_inv(data, 0xff, size);
}

/* The provider can neither program nor erase: nothing on the disk changes. */
static bool sftl_read_only(const struct apple_sftl *sftl)
{
	return !sftl->ppn->ops->program_page && !sftl->ppn->ops->erase_block;
}

static int sftl_read_page(struct apple_sftl *sftl, unsigned int bus,
			  unsigned int cau, unsigned int block,
			  unsigned int page, bool context, u8 *data, u8 *oob)
{
	u8 status;
	int ret;

	sftl->cached_page = U32_MAX;
	sftl->media_reads++;
	ret = sftl->ppn->ops->read_page(sftl->ppn->priv, bus, cau, block,
					 page, context, data, oob, &status);
	if (ret)
		return ret;
	/* The data of a page the package wants rewritten (42) is good. A
	 * read-only disk leaves it to iOS; a writer moves the live pages of
	 * its block (sftl_refresh_move()).
	 */
	if (status == 0x42 && !context && block < SFTL_MAX_BLOCKS &&
	    !sftl_read_only(sftl) && !test_and_set_bit(block, sftl->refresh_due))
		dev_info_ratelimited(sftl->ppn->dev,
				     "bus %u CAU %u block %u page %u: page wants a refresh\n",
				     bus, cau, block, page);
	if (status != 0x40 && status != 0x42 && status != 0x49) {
		dev_warn_ratelimited(sftl->ppn->dev,
				     "bus %u CAU %u block %u page %u%s: page status %#04x\n",
				     bus, cau, block, page, context ? " (SLC)" : "", status);
		/*
		 * A page the package retired (45) holds nothing to read. The
		 * block scan passes over a block whose first page says so
		 * (Project Cascadia's reader reads past it too) and the writer
		 * never erases or programs it; anything that needs data there
		 * still fails.
		 */
		if (status == 0x45)
			return -ENXIO;
		return -EIO;
	}
	if (status == 0x49 && (!sftl_erased(data, sftl->psize) ||
			       !sftl_erased(oob, sftl->osize)))
		return -EBADMSG;
	return 0;
}

static int sftl_translate(struct apple_sftl *sftl, u32 address,
			  unsigned int *bus, unsigned int *cau,
			  unsigned int *block, unsigned int *page,
			  unsigned int *chunk)
{
	u32 offset;
	unsigned int lane, wanted, count;
	u16 bitmap;

	if (address >= sftl_provider(sftl))
		return -ERANGE;
	*chunk = address % sftl->lpp;
	*block = address / sftl_stride(sftl);
	offset = (address % sftl_stride(sftl)) / sftl->lpp;
	bitmap = sftl->lanes[*block];
	count = hweight16(bitmap);
	if (!count || offset / count >= sftl->geo->pages)
		return -ERANGE;
	*page = offset / count;
	wanted = offset % count;
	for (lane = 0; lane < sftl->geo->lanes; lane++) {
		if (!(bitmap & BIT(lane)))
			continue;
		if (!wanted--)
			break;
	}
	*bus = lane & 1;
	*cau = lane >> 1;
	return 0;
}

static void sftl_prefetch_drop(struct apple_sftl *sftl)
{
	unsigned int i;

	if (!sftl->prefetch)
		return;
	for (i = 0; i < SFTL_PREFETCH; i++)
		sftl->prefetch->physical[i] = U32_MAX;
}

static bool sftl_take_prefetched(struct apple_sftl *sftl, u32 physical)
{
	struct sftl_prefetch *p = sftl->prefetch;
	unsigned int i;

	if (!p)
		return false;
	for (i = 0; i < SFTL_PREFETCH; i++) {
		if (p->physical[i] != physical)
			continue;
		p->physical[i] = U32_MAX;
		memcpy(sftl->page, p->data[i], sftl->psize);
		memcpy(sftl->oob, p->oob[i], sftl->osize);
		return true;
	}
	return false;
}

static void sftl_prefetch_free(struct sftl_prefetch *p)
{
	unsigned int i;

	if (!p)
		return;
	for (i = 0; i < SFTL_PREFETCH; i++)
		kfree(p->data[i]);
	kfree(p);
}

static int sftl_translate(struct apple_sftl *sftl, u32 address,
			  unsigned int *bus, unsigned int *cau,
			  unsigned int *block, unsigned int *page,
			  unsigned int *chunk);
static bool sftl_known_blank(const struct apple_sftl *sftl, u32 address);

/*
 * Read the physical pages of up to SFTL_PREFETCH addresses in one read_pages
 * command, bus 0's rows first. Pages known blank, already prefetched or not
 * translatable are left to the single-page path; so is everything when the
 * provider has no read_pages, a buffer cannot be had, or the command fails.
 */
static void sftl_prefetch(struct apple_sftl *sftl, const u32 *addresses, unsigned int n)
{
	struct sftl_prefetch *p = sftl->prefetch;
	unsigned int i, j, k, rows = 0, bus;
	u32 slot[SFTL_PREFETCH];

	if (!sftl->ppn->ops->read_pages || n < 2)
		return;
	if (!p) {
		/* A targeted reload whose writer has none reads page by page. */
		if (sftl->prefetch_borrowed)
			return;
		p = kzalloc(sizeof(*p), GFP_KERNEL);
		if (!p)
			return;
		for (i = 0; i < SFTL_PREFETCH; i++) {
			p->data[i] = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
			p->physical[i] = U32_MAX;
			if (!p->data[i]) {
				sftl_prefetch_free(p);
				return;
			}
		}
		sftl->prefetch = p;
	}
	sftl_prefetch_drop(sftl);
	for (bus = 0; bus < 2; bus++) {
		for (i = 0; i < n && rows < SFTL_PREFETCH; i++) {
			unsigned int b, cau, block, page, chunk;
			u32 physical = addresses[i] / sftl->lpp;

			if (sftl_translate(sftl, addresses[i], &b, &cau, &block, &page, &chunk) ||
			    b != bus || sftl_known_blank(sftl, addresses[i]) ||
			    physical == sftl->cached_page)
				continue;
			for (j = 0; j < rows; j++)
				if (slot[j] == physical)
					break;
			if (j < rows)
				continue;
			slot[rows] = physical;
			p->rows[rows] = (struct apple_ppn_read) {
				.bus = b, .cau = cau, .block = block, .page = page,
				.data = p->data[rows], .oob = p->oob[rows],
			};
			rows++;
		}
	}
	if (rows < 2)
		return;
	sftl->media_reads += rows;
	p->commands++;
	if (sftl->ppn->ops->read_pages(sftl->ppn->priv, p->rows, rows))
		return;
	for (k = 0; k < rows; k++) {
		const struct apple_ppn_read *r = &p->rows[k];

		/* What sftl_read_page() takes without a second look. */
		if (r->ret || (r->status != 0x40 && r->status != 0x49) ||
		    (r->status == 0x49 && (!sftl_erased(r->data, sftl->psize) ||
					   !sftl_erased(r->oob, sftl->osize))))
			continue;
		p->physical[k] = slot[k];
		p->pages++;
	}
}

/* Prefetch positions [first, first + count) of a block, in page units. */
static void sftl_prefetch_block(struct apple_sftl *sftl, u32 block, u32 first, u32 count)
{
	u32 addresses[SFTL_PREFETCH], i;

	count = min(count, SFTL_PREFETCH);
	for (i = 0; i < count; i++)
		addresses[i] = block * sftl_stride(sftl) + (first + i) * sftl->lpp;
	sftl_prefetch(sftl, addresses, count);
}

/* A position this writer has proven blank; only a targeted reload asks. */
static bool sftl_known_blank(const struct apple_sftl *sftl, u32 address)
{
	const struct apple_sftl *warm = sftl->warm;
	u32 stride = sftl_stride(sftl), block = address / stride;
	u16 filled;

	if (!warm || !warm->known)
		return false;
	filled = warm->known_filled[block];
	return filled != SFTL_FILL_UNKNOWN && (address % stride) / sftl->lpp >= filled;
}

static int sftl_read_address(struct apple_sftl *sftl, u32 address,
			     unsigned int *chunk)
{
	unsigned int bus, cau, block, page;
	u32 physical = address / sftl->lpp;
	int ret;

	ret = sftl_translate(sftl, address, &bus, &cau, &block, &page, chunk);
	if (ret)
		return ret;
	if (sftl_known_blank(sftl, address)) {
		memset(sftl->page, 0xff, sftl->psize);
		memset(sftl->oob, 0xff, sftl->osize);
		sftl->cached_page = physical;
		return 0;
	}
	if (sftl_take_prefetched(sftl, physical)) {
		sftl->cached_page = physical;
		return 0;
	}
	ret = sftl_read_page(sftl, bus, cau, block, page, false,
			     sftl->page, sftl->oob);
	if (!ret)
		sftl->cached_page = physical;
	return ret;
}

/*
 * Readers that take the chunks of one physical page one after another (the
 * block layer, the context decode, a snapshot) read the page once. Checks
 * that read a page again to see what the media holds now never use this;
 * every program, erase and provider read clears the cache.
 * read_cache_hits/read_cache_misses count the pages it served and read.
 */
static ulong read_cache_hits, read_cache_misses;
module_param(read_cache_hits, ulong, 0444);
module_param(read_cache_misses, ulong, 0444);

static int sftl_read_cached(struct apple_sftl *sftl, u32 address, unsigned int *chunk)
{
	if (address / sftl->lpp == sftl->cached_page && address < sftl_provider(sftl)) {
		*chunk = address % sftl->lpp;
		read_cache_hits++;
		return 0;
	}
	read_cache_misses++;
	return sftl_read_address(sftl, address, chunk);
}

/* Hooks of the known media (see struct apple_sftl). Caller holds the lock. */
static u32 sftl_block_positions(const struct apple_sftl *sftl, u32 block)
{
	return hweight16(sftl->lanes[block]) * sftl->geo->pages;
}

static void sftl_known_programmed(struct apple_sftl *sftl, u32 address, const u8 *oob,
				  bool ok)
{
	u32 stride = sftl_stride(sftl), block = address / stride;
	u32 position = (address % stride) / sftl->lpp;
	u16 filled;

	if (!sftl->known)
		return;
	/* A failed program can leave any state. Without its head nothing is known. */
	if (!ok && !position) {
		sftl->known = false;
		return;
	}
	if (!ok) {
		sftl->known_filled[block] = SFTL_FILL_UNKNOWN;
		__clear_bit(block, sftl->known_tail);
		return;
	}
	if (!position) {
		memcpy(sftl->known_heads + block * SFTL_META, oob, SFTL_META);
		__clear_bit(block, sftl->known_blank_head);
	}
	if (position == sftl_block_positions(sftl, block) - 1) {
		memcpy(sftl->known_tails + block * sftl->osize, oob, sftl->osize);
		__set_bit(block, sftl->known_tail);
	}
	filled = sftl->known_filled[block];
	sftl->known_filled[block] = filled == position ? position + 1 : SFTL_FILL_UNKNOWN;
}

/* Every page of the block reads blank (a verified erase or a full scan). */
static void sftl_known_blank_block(struct apple_sftl *sftl, u32 block)
{
	if (!sftl->known)
		return;
	memset(sftl->known_heads + block * SFTL_META, 0xff, SFTL_META);
	__set_bit(block, sftl->known_blank_head);
	memset(sftl->known_tails + block * sftl->osize, 0xff, sftl->osize);
	__set_bit(block, sftl->known_tail);
	sftl->known_filled[block] = 0;
}

static struct sftl_run *sftl_find(struct apple_sftl *sftl, u32 logical)
{
	struct rb_node *node = sftl->runs.rb_node;

	while (node) {
		struct sftl_run *run = rb_entry(node, struct sftl_run, node);

		if (logical < run->start)
			node = node->rb_left;
		else if (logical >= run->end)
			node = node->rb_right;
		else
			return run;
	}
	return NULL;
}

static void sftl_insert(struct apple_sftl *sftl, struct sftl_run *run)
{
	struct rb_node **link = &sftl->runs.rb_node, *parent = NULL;

	while (*link) {
		struct sftl_run *entry = rb_entry(*link, struct sftl_run, node);

		parent = *link;
		link = run->start < entry->start ? &parent->rb_left :
						  &parent->rb_right;
	}
	rb_link_node(&run->node, parent, link);
	rb_insert_color(&run->node, &sftl->runs);
	sftl->nr_runs++;
}

static int sftl_add_run(struct apple_sftl *sftl, u32 start, u32 end, u32 provider)
{
	struct sftl_run *run;

	if (start >= end || end > sftl->geo->lpages ||
	    (provider != SFTL_UNMAPPED &&
	     (provider >= sftl_provider(sftl) || end - start > sftl_provider(sftl) - provider)))
		return -EBADMSG;
	run = kmalloc(sizeof(*run), GFP_KERNEL);
	if (!run)
		return -ENOMEM;
	run->start = start;
	run->end = end;
	run->provider = provider;
	sftl_insert(sftl, run);
	return 0;
}

static int sftl_split(struct apple_sftl *sftl, u32 point)
{
	struct sftl_run *left = sftl_find(sftl, point), *right;

	if (!left)
		return -EBADMSG;
	if (left->start == point)
		return 0;
	right = kmalloc(sizeof(*right), GFP_KERNEL);
	if (!right)
		return -ENOMEM;
	right->start = point;
	right->end = left->end;
	right->provider = left->provider == SFTL_UNMAPPED ? SFTL_UNMAPPED :
			  left->provider + point - left->start;
	left->end = point;
	sftl_insert(sftl, right);
	return 0;
}

static bool sftl_contiguous(struct sftl_run *left, struct sftl_run *right)
{
	return left->end == right->start &&
		((left->provider == SFTL_UNMAPPED && right->provider == SFTL_UNMAPPED) ||
		 (left->provider != SFTL_UNMAPPED && right->provider != SFTL_UNMAPPED &&
		  left->provider + left->end - left->start == right->provider));
}

static void sftl_merge(struct apple_sftl *sftl, struct sftl_run *run)
{
	struct rb_node *node = rb_prev(&run->node);
	struct sftl_run *neighbor;

	if (node) {
		neighbor = rb_entry(node, struct sftl_run, node);
		if (sftl_contiguous(neighbor, run)) {
			neighbor->end = run->end;
			rb_erase(&run->node, &sftl->runs);
			kfree(run);
			sftl->nr_runs--;
			run = neighbor;
		}
	}
	node = rb_next(&run->node);
	if (!node)
		return;
	neighbor = rb_entry(node, struct sftl_run, node);
	if (sftl_contiguous(run, neighbor)) {
		run->end = neighbor->end;
		rb_erase(node, &sftl->runs);
		kfree(neighbor);
		sftl->nr_runs--;
	}
}

static int sftl_replace(struct apple_sftl *sftl, u32 start, u32 length, u32 address)
{
	struct sftl_run *run, *new, *retired = NULL;
	struct rb_node *node, *next;
	u32 end;
	int ret;

	if (!length || start >= sftl->geo->lpages || length > sftl->geo->lpages - start ||
	    (address != SFTL_UNMAPPED &&
	     (address >= sftl_provider(sftl) || length > sftl_provider(sftl) - address)))
		return -EBADMSG;
	end = start + length;
	ret = sftl_split(sftl, start);
	if (ret)
		return ret;
	if (end < sftl->geo->lpages) {
		ret = sftl_split(sftl, end);
		if (ret)
			return ret;
	}
	new = kmalloc(sizeof(*new), GFP_KERNEL);
	if (!new)
		return -ENOMEM;
	run = sftl_find(sftl, start);
	for (node = &run->node; node; node = next) {
		run = rb_entry(node, struct sftl_run, node);
		if (run->start >= end)
			break;
		next = rb_next(node);
		rb_erase(node, &sftl->runs);
		run->retired_next = retired;
		retired = run;
		sftl->nr_runs--;
	}
	new->start = start;
	new->end = end;
	new->provider = address;
	sftl_insert(sftl, new);
	sftl_merge(sftl, new);
	/* The replacement is now committed in memory. Credit its destination,
	 * then release the detached references so a block never appears free
	 * before the new map exists.
	 */
	sftl_change_live_refs(sftl, address, length, true);
	while (retired) {
		run = retired;
		retired = run->retired_next;
		sftl_change_live_refs(sftl, run->provider, run->end - run->start, false);
		kfree(run);
	}
	return 0;
}

static int sftl_apply_trim(struct apple_sftl *sftl, const u8 *payload)
{
	u32 count, offset;
	int ret;

	count = get_unaligned_le32(payload);
	if (count > (SFTL_CHUNK - 4) / 8)
		return -EBADMSG;
	/* Validate every extent before changing the live map. */
	for (offset = 0; offset < count; offset++) {
		u32 start = get_unaligned_le32(payload + 4 + offset * 8);
		u32 length = get_unaligned_le32(payload + 8 + offset * 8);

		if (length && (start >= sftl->geo->lpages ||
			       length > sftl->geo->lpages - start))
			return -EBADMSG;
	}
	for (offset = 0; offset < count; offset++) {
		u32 start = get_unaligned_le32(payload + 4 + offset * 8);
		u32 length = get_unaligned_le32(payload + 8 + offset * 8);

		if (!length)
			continue;
		ret = sftl_replace(sftl, start, length, SFTL_UNMAPPED);
		if (ret)
			return ret;
	}
	return 0;
}

static int sftl_record_add(struct sftl_records *records, u64 stamp,
			   u32 key, u32 address)
{
	struct sftl_record *new;
	u32 capacity;

	if (records->count == SFTL_MAX_PROVIDER)
		return -E2BIG;
	if (records->count == records->capacity) {
		capacity = min_t(u32, max(records->capacity * 2, 256U), SFTL_MAX_PROVIDER);
		new = kvrealloc(records->items, array_size(capacity, sizeof(*new)),
				GFP_KERNEL);
		if (!new)
			return -ENOMEM;
		records->items = new;
		records->capacity = capacity;
	}
	records->items[records->count++] = (struct sftl_record) {
		.stamp = stamp, .key = key, .address = address,
	};
	return 0;
}

static int sftl_record_compare(const void *a, const void *b)
{
	u64 left = ((const struct sftl_record *)a)->stamp & SFTL_SEQUENCE;
	u64 right = ((const struct sftl_record *)b)->stamp & SFTL_SEQUENCE;

	return left < right ? -1 : left > right;
}

#define SFTL_VFL_COPIES 4
#define SFTL_VFL_HEADER 0xff

struct sftl_vfl_slot {
	u32 age;
	u8 tag, copies;
};

struct sftl_vfl_scan {
	struct sftl_vfl_slot slots[2][SFTL_MAX_VFL_PAGES];
	u8 sample[APPLE_PPN_PAGE_SIZE + APPLE_PPN_OOB_SIZE];
	u8 reference_data[APPLE_PPN_PAGE_SIZE];
};

static int sftl_vfl_members(struct apple_sftl *sftl)
{
	struct apple_sftl_vfl_member *members = sftl->vfl_source.members;
	unsigned int lane = 0, i, j, seed;
	u16 block = 0;
	u8 status;
	int ret;

	/* An interrupted erase can remove the usual lane-zero seed. Search only
	 * page zero in the measured bootstrap blocks for a surviving member list.
	 * Where both VFL banks are bootstrap blocks, the older one may be erased.
	 */
	for (seed = 0; seed < sftl->geo->nr_bootstrap; seed++) {
		block = sftl->geo->bootstrap[seed];
		for (lane = 0; lane < sftl->geo->lanes; lane++) {
			sftl->cached_page = U32_MAX;
			sftl->media_reads++;
			ret = sftl->ppn->ops->read_page(sftl->ppn->priv, lane & 1, lane >> 1,
							block, 0, true, sftl->page,
							sftl->oob, &status);
			if (ret) {
				dev_warn(sftl->ppn->dev, "VFL bootstrap block %u lane %u: read failed (%d)\n",
					 block, lane, ret);
				return ret;
			}
			/* Some nonmembers report 45 at the bootstrap coordinate. Once
			 * discovered, every actual member is reread with strict status.
			 */
			if (status == 0x45)
				continue;
			/* Refreshed by iOS: the writer never rewrites the VFL. */
			if (status == 0x42)
				status = 0x40;
			if (status != 0x40 && status != 0x49) {
				dev_warn(sftl->ppn->dev, "VFL bootstrap block %u lane %u: page status %#04x\n",
					 block, lane, status);
				return -EIO;
			}
			if (status == 0x40 && get_unaligned_le32(sftl->oob) == 0x00ffff20)
				break;
			if (!sftl_erased(sftl->page, sftl->psize) ||
			    !sftl_erased(sftl->oob, sftl->osize))
				return -EBADMSG;
		}
		if (lane < sftl->geo->lanes)
			break;
	}
	if (seed == sftl->geo->nr_bootstrap)
		return -EBADMSG;
	for (i = 0; i < 8; i++) {
		const u8 *row = sftl->page + 0x100 + 4 * i;

		members[i].block = get_unaligned_le16(row);
		members[i].lane = row[2];
		if (members[i].block < sftl->geo->vfl_first ||
		    members[i].block >= sftl->geo->blocks ||
		    members[i].lane >= sftl->geo->lanes || row[3]) {
			dev_dbg(sftl->ppn->dev,
				"VFL member %u: block %u lane %u (%02x), profile expects blocks %u..%u\n",
				i, members[i].block, members[i].lane, row[3],
				sftl->geo->vfl_first, sftl->geo->blocks - 1);
			return -EBADMSG;
		}
		for (j = 0; j < i; j++)
			if (members[j].block == members[i].block && members[j].lane == members[i].lane)
				return -EBADMSG;
		__set_bit(members[i].block, sftl->vfl_reserved);
	}
	if (lane || seed) {
		for (i = 0; i < 8; i++)
			if (members[i].lane == lane && members[i].block == block)
				return 0;
		return -EBADMSG;
	}
	return 0;
}

static int sftl_vfl_read(struct apple_sftl *sftl, unsigned int group, unsigned int copy,
			 unsigned int page)
{
	const struct apple_sftl_vfl_member *member = &sftl->vfl_source.members[group * 4 + copy];

	return sftl_read_page(sftl, member->lane & 1, member->lane >> 1, member->block,
			      page, true, sftl->page, sftl->oob);
}

static int sftl_vfl_read_slot(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			      unsigned int group, unsigned int page, struct sftl_vfl_slot *slot)
{
	const struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	unsigned int copy, i;
	int ret;

	for (copy = 0; copy < SFTL_VFL_COPIES; copy++) {
		ret = sftl_vfl_read(sftl, group, copy, page);
		if (ret)
			return ret;
		if (sftl_erased(sftl->oob, sftl->osize)) {
			if (!sftl_erased(sftl->page, sftl->psize))
				return -EBADMSG;
			continue;
		}
		if (slot->copies) {
			if (memcmp(scan->sample, sftl->page, sftl->psize) ||
			    memcmp(scan->sample + sftl->psize, sftl->oob,
				   sftl->osize))
				return -EBADMSG;
		} else {
			if (sftl->oob[0] != 0x20 || sftl->oob[3])
				return -EBADMSG;
			slot->tag = sftl->oob[1];
			slot->age = get_unaligned_le32(sftl->oob + 4);
			if (slot->age < BIT(31))
				return -EOPNOTSUPP;
			if (slot->tag == SFTL_VFL_HEADER) {
				if (sftl->oob[2] != 0xff)
					return -EBADMSG;
				for (i = 0; i < 8; i++) {
					const u8 *row = sftl->page + 0x100 + 4 * i;
					const struct apple_sftl_vfl_member *m = &source->members[i];

					if (get_unaligned_le16(row) != m->block ||
					    row[2] != m->lane || row[3])
						return -EBADMSG;
				}
			} else if (!page || slot->tag >= sftl->geo->lanes || sftl->oob[2]) {
				return -EBADMSG;
			}
			memcpy(scan->sample, sftl->page, sftl->psize);
			memcpy(scan->sample + sftl->psize, sftl->oob,
			       sftl->osize);
		}
		slot->copies |= BIT(copy);
	}
	return 0;
}

/* Verify the replica set again when a checkpoint or table is consumed.
 * sample then contains the complete first programmed page and its tag.
 */
static int sftl_vfl_reread(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			   unsigned int group, unsigned int page)
{
	const struct sftl_vfl_slot *expected = &scan->slots[group][page];
	struct sftl_vfl_slot actual = {};
	int ret = sftl_vfl_read_slot(sftl, scan, group, page, &actual);

	if (ret)
		return ret;
	if (!actual.copies || actual.copies != expected->copies ||
	    actual.age != expected->age || actual.tag != expected->tag)
		return -EBADMSG;
	return 0;
}

static int sftl_vfl_index(struct apple_sftl *sftl, struct sftl_vfl_scan *scan)
{
	struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	unsigned int group, page;
	bool have_checkpoint = false;
	int ret;

	for (group = 0; group < 2; group++) {
		for (page = 0; page < sftl->geo->vfl_pages; page++) {
			struct sftl_vfl_slot *slot = &scan->slots[group][page];

			ret = sftl_vfl_read_slot(sftl, scan, group, page, slot);
			if (ret)
				return ret;
			if (!slot->copies)
				continue;
			if (!scan->slots[group][0].copies ||
			    (u64)slot->age + page != scan->slots[group][0].age)
				return -EBADMSG;
			if (group && slot->age <= scan->slots[0][0].age) {
				u32 other = scan->slots[0][0].age - slot->age;

				if (other < sftl->geo->vfl_pages && scan->slots[0][other].copies)
					return -EBADMSG;
			}
			if (slot->copies != 0xf) {
				sftl->vfl_degraded = true;
				continue;
			}
			if (slot->tag == SFTL_VFL_HEADER &&
			    (!have_checkpoint || slot->age < source->age)) {
				have_checkpoint = true;
				source->age = slot->age;
				source->group = group;
				source->page = page;
			}
		}
		/* A blank page 0 means the whole bank is blank: a later page
		 * without page 0 was refused above.
		 */
		if (scan->slots[group][0].copies != 0xf &&
		    (scan->slots[group][0].copies || !sftl->geo->blank_vfl_bank))
			sftl->vfl_degraded = true;
	}
	return have_checkpoint ? 0 : -EBADMSG;
}

static int sftl_vfl_load_refs(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			      unsigned int group, unsigned int page, u16 *refs)
{
	const struct sftl_vfl_slot *header = &scan->slots[group][page];
	unsigned int lane;
	int ret;

	ret = sftl_vfl_reread(sftl, scan, group, page);
	if (ret)
		return ret;
	/* The 13G36 loader compares FTLSuBlks (+12) with VFLSuBlks
	 * (+14). An older, smaller FTL is a different address space.
	 *
	 * Units of one package carry different counts: two iPad mini 1 with
	 * the 1056-block SanDisk package have 1046 and 1047 superblocks, and
	 * iOS sized each one's context by its own header (Project Cascadia's
	 * reader takes the count from there, sftl_geo_set_num_sb()). The
	 * disk takes the header's count when both fields agree, it stays
	 * below the VFL blocks and within 16 of the profile's. The writer
	 * keeps to both counts' common part (sftl_block_protected()).
	 */
	{
		u16 ftl = get_unaligned_le16(scan->sample + 12);

		if (ftl != sftl->geo->subblocks &&
		    ftl == get_unaligned_le16(scan->sample + 14) && ftl &&
		    ftl <= sftl->geo->vfl_first && ftl <= SFTL_MAX_SUBBLOCKS &&
		    ftl + 16 >= sftl->geo->subblocks) {
			dev_info(sftl->ppn->dev, "%u superblocks, as the VFL header says (profile %u)\n",
				 ftl, sftl->geo->subblocks);
			sftl->medium.subblocks = ftl;
		}
	}
	if (get_unaligned_le16(scan->sample + 10) != 16 ||
	    get_unaligned_le16(scan->sample + 12) != sftl->geo->subblocks ||
	    get_unaligned_le16(scan->sample + 14) != sftl->geo->subblocks) {
		dev_dbg(sftl->ppn->dev,
			"VFL header +10 %u, FTL superblocks %u, VFL superblocks %u; profile expects 16, %u\n",
			get_unaligned_le16(scan->sample + 10),
			get_unaligned_le16(scan->sample + 12),
			get_unaligned_le16(scan->sample + 14), sftl->geo->subblocks);
		return -EOPNOTSUPP;
	}
	for (lane = 0; lane < sftl->geo->lanes; lane++) {
		const struct sftl_vfl_slot *table;
		u16 ref = get_unaligned_le16(scan->sample + 0x200 + 32 * lane);
		u16 row = ref & 0x7fff;

		if (row >= sftl->geo->vfl_pages)
			return -EBADMSG;
		table = &scan->slots[ref >> 15][row];
		/* A stale reference can point at the same lane in a later bank cycle. */
		if (table->copies != 0xf || table->tag != lane || table->age <= header->age)
			return -EBADMSG;
		refs[lane] = ref;
	}
	return 0;
}

static int sftl_vfl_same_table(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			       u16 ref, unsigned int group, unsigned int page)
{
	unsigned int block, subblocks = sftl->geo->subblocks, blocks = sftl->geo->blocks;
	int ret;

	ret = sftl_vfl_reread(sftl, scan, ref >> 15, ref & 0x7fff);
	if (ret)
		return ret;
	memcpy(scan->reference_data, scan->sample, sftl->psize);
	ret = sftl_vfl_reread(sftl, scan, group, page);
	if (ret)
		return ret;
	if (memcmp(scan->reference_data, scan->sample, 2 * subblocks) ||
	    memcmp(scan->reference_data + 2 * blocks, scan->sample + 2 * blocks,
		   sftl->psize - 2 * blocks))
		return -EBADMSG;
	/* Two trailing physical indices are outside every supported FTL
	 * address. Older inactive marker flags can differ during rotation.
	 */
	for (block = subblocks; block < blocks; block++) {
		u16 old = get_unaligned_le16(scan->reference_data + 2 * block);
		u16 new = get_unaligned_le16(scan->sample + 2 * block);

		if (old != new && !(old & new & BIT(15)))
			return -EBADMSG;
	}
	return 0;
}

/* During healthy rotation, unpublished table copies reproduce the source
 * payload. An updated table that the selected checkpoint does not name can
 * change ownership: a previous map alone is then insufficient for recovery.
 */
static int sftl_vfl_check_tail(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			       const u16 *refs)
{
	const struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	u16 other[SFTL_MAX_LANES];
	unsigned int group, page, lane;
	int ret;

	for (group = 0; group < 2; group++)
		for (page = 0; page < sftl->geo->vfl_pages; page++) {
			const struct sftl_vfl_slot *slot = &scan->slots[group][page];

			if (!slot->copies || slot->age > source->age ||
			    (group == source->group && page == source->page))
				continue;
			if (slot->age == source->age)
				return -EBADMSG;
			sftl->vfl_degraded = true;
			if (slot->tag != SFTL_VFL_HEADER) {
				ret = sftl_vfl_same_table(sftl, scan, refs[slot->tag], group, page);
				if (ret)
					return ret;
				continue;
			}
			ret = sftl_vfl_load_refs(sftl, scan, group, page, other);
			if (ret)
				return ret;
			for (lane = 0; lane < sftl->geo->lanes; lane++) {
				if (other[lane] == refs[lane])
					continue;
				ret = sftl_vfl_same_table(sftl, scan, refs[lane],
							  other[lane] >> 15, other[lane] & 0x7fff);
				if (ret)
					return ret;
			}
		}
	return 0;
}

static int sftl_vfl(struct apple_sftl *sftl)
{
	const struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	struct sftl_vfl_scan *scan;
	u16 refs[SFTL_MAX_LANES];
	unsigned int lane, block;
	int ret;

	ret = sftl_vfl_members(sftl);
	if (ret)
		return ret;
	scan = kvzalloc(sizeof(*scan), GFP_KERNEL);
	if (!scan)
		return -ENOMEM;
	ret = sftl_vfl_index(sftl, scan);
	if (ret)
		goto out;
	ret = sftl_vfl_load_refs(sftl, scan, source->group, source->page, refs);
	if (ret)
		goto out;
	ret = sftl_vfl_check_tail(sftl, scan, refs);
	if (ret)
		goto out;
	for (lane = 0; lane < sftl->geo->lanes; lane++) {
		u16 ref = refs[lane];

		if (!source->page && (ref >> 15) != source->group)
			sftl->vfl_degraded = true;
		ret = sftl_vfl_reread(sftl, scan, ref >> 15, ref & 0x7fff);
		if (ret)
			goto out;
		for (block = 0; block < sftl->geo->blocks; block++) {
			u16 value = get_unaligned_le16(scan->sample + block * 2);

			if (!(value & BIT(15))) {
				sftl->lanes[block] |= BIT(lane);
				if (value)
					__set_bit(block, sftl->unknown_lane_flags);
			}
		}
	}
out:
	kvfree(scan);
	return ret;
}

int apple_sftl_vfl_source(struct apple_sftl *sftl, struct apple_sftl_vfl_source *out)
{
	int ret = 0;

	if (!sftl || !out)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	if (sftl->vfl_degraded || sftl->context_degraded || sftl->failed)
		ret = -EROFS;
	else
		*out = sftl->vfl_source;
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_vfl_source);

/* Qualified SLC operations also exclude writes through raw MTD. The mount's
 * mutex keeps foreground writes, checkpoints and bank rotation serialized.
 */
int apple_sftl_rotate_vfl(struct apple_sftl *sftl, const struct apple_sftl_vfl_ops *ops,
			 void *priv)
{
	struct apple_sftl *cold;
	bool started = false;
	int ret;

	if (!sftl || !ops || !ops->erase || !ops->program || !sftl->geo->writer || sftl->lpp != 4 ||
	    sftl->geo->blank_vfl_bank)
		return -EOPNOTSUPP;
	cold = kvzalloc(sizeof(*cold), GFP_NOIO);
	if (!cold)
		return -ENOMEM;
	mutex_lock(&sftl->lock);
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	if (sftl->vfl_degraded || sftl->context_degraded) {
		ret = -EROFS;
		goto out;
	}
	ret = apple_sftl_vfl_rotate_checked(sftl->ppn, &sftl->vfl_source, ops, priv, &started);
	if (ret)
		goto out;
	cold->ppn = sftl->ppn;
	cold->profile = sftl->profile;
	cold->medium = sftl->medium;
	cold->geo = &cold->medium;
	cold->lpp = sftl->lpp;
	cold->psize = sftl->psize;
	cold->osize = sftl->osize;
	cold->page = sftl->page;
	cold->cached_page = U32_MAX;
	ret = sftl_vfl(cold);
	if (ret)
		goto out;
	if (cold->vfl_degraded || cold->vfl_source.group == sftl->vfl_source.group ||
	    cold->vfl_source.page != sftl->geo->lanes + 1 ||
	    cold->vfl_source.age >= sftl->vfl_source.age ||
	    memcmp(cold->vfl_source.members, sftl->vfl_source.members, sizeof(sftl->vfl_source.members)) ||
	    memcmp(cold->lanes, sftl->lanes, sizeof(sftl->lanes)) ||
	    memcmp(cold->vfl_reserved, sftl->vfl_reserved, sizeof(sftl->vfl_reserved)) ||
	    memcmp(cold->unknown_lane_flags, sftl->unknown_lane_flags, sizeof(sftl->unknown_lane_flags))) {
		ret = -EBADMSG;
		goto out;
	}
	sftl->vfl_source = cold->vfl_source;
out:
	/* The rotation shared the page buffer and changed the VFL's blocks. */
	sftl->cached_page = U32_MAX;
	sftl_prefetch_drop(sftl);
	sftl->known = false;
	if (ret && started)
		sftl->failed = true;
	mutex_unlock(&sftl->lock);
	kvfree(cold);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_rotate_vfl);


static int sftl_context_names(struct apple_sftl *sftl, const u8 *payload,
			      u16 *pending, u32 *count)
{
	u32 names = get_unaligned_le32(payload), i;

	if (!names || names > SFTL_MAX_CONTEXTS)
		return -EBADMSG;
	for (i = 0; i < names; i++) {
		u32 name = get_unaligned_le32(payload + 4 + i * 4);

		if (!name || name >= sftl->geo->subblocks)
			return -EBADMSG;
		if (test_bit(name, sftl->reserved))
			continue;
		if (*count == SFTL_MAX_CONTEXTS)
			return -E2BIG;
		__set_bit(name, sftl->reserved);
		pending[(*count)++] = name;
	}
	return 0;
}

static void sftl_clear_runs(struct apple_sftl *sftl)
{
	struct rb_node *node;

	while ((node = rb_first(&sftl->runs))) {
		rb_erase(node, &sftl->runs);
		kfree(rb_entry(node, struct sftl_run, node));
	}
	sftl->nr_runs = 0;
	if (sftl->live_refs)
		memset(sftl->live_refs, 0,
		       array_size(sftl->geo->blocks, sizeof(*sftl->live_refs)));
	sftl->live_refs_valid = false;
}

static int sftl_load_ranges(struct apple_sftl *sftl, const u8 *payload, u32 *cursor,
			    bool *short_range)
{
	u32 value = get_unaligned_le32(payload + 4), offset, lpages = sftl->geo->lpages;

	if (value == U32_MAX)
		return *cursor == lpages && get_unaligned_le32(payload) == U32_MAX ?
			0 : -EBADMSG;
	if (value != 0xfffffff0 || get_unaligned_le32(payload) != *cursor ||
	    *cursor == lpages)
		return -EBADMSG;

	for (offset = 8; offset < SFTL_CHUNK; offset += 8) {
		u32 length = get_unaligned_le32(payload + offset + 4);
		int ret;

		value = get_unaligned_le32(payload + offset);
		if (value == U32_MAX)
			break;
		if (!length || length > lpages - *cursor)
			return -EBADMSG;
		if (value == BIT(fls(sftl_provider(sftl) * 2 - 1) - 1) - 1)
			value = SFTL_UNMAPPED;
		ret = sftl_add_run(sftl, *cursor, *cursor + length, value);
		if (ret)
			return ret;
		*cursor += length;
	}
	/* A save interrupted between programs can end only after complete
	 * 511-pair fragments until the whole logical address space is covered.
	 */
	if (offset != SFTL_CHUNK && *cursor < lpages)
		*short_range = true;
	return offset == 8 ? -EBADMSG : 0;
}

/* Native initial allocation takes an erased free block. A blank head alone
 * can also describe an unnamed context spare, a reserved block or a stream.
 * An older saved role can veto a new allocation while that fallback exists.
 */
static int sftl_load_block_roles(struct apple_sftl *sftl, const u8 *meta, const u8 *payload,
				 bool selected)
{
	u32 block = get_unaligned_le16(meta + 8), count = get_unaligned_le16(meta + 10);

	while (count--) {
		u8 role = payload[0];
		u16 live = get_unaligned_le16(payload + 2);

		if (selected) {
			/* 12H321 saves a former context site it has since filled
			 * with data as context (its scan types it from its pages);
			 * live pages then make it data, as for a free role.
			 */
			if (role == SFTL_CONTEXT && live && sftl->geo->stale_context_role)
				role = 0;
			if (role == SFTL_CONTEXT && live)
				return -EBADMSG;
			if ((role == SFTL_CLEAN_FREE || role == SFTL_DIRTY_FREE) && live)
				role = 0;
			sftl->roles[block] = role;
			sftl->block_flags[block] = payload[1];
			sftl->wear[block] = get_unaligned_le16(payload + 6);
		} else if (role != SFTL_CLEAN_FREE || live) {
			__set_bit(block, sftl->fallback_occupied);
		}
		block++;
		payload += 8;
	}
	return 0;
}

/* -ENODATA distinguishes a valid prefix from malformed records or a read error. */
static int sftl_decode_generation(struct apple_sftl *sftl, const struct sftl_records *records,
				  u32 first, u32 end, unsigned long *named, bool *short_map)
{
	u32 cursor = 0, map_records = 0, i, previous_order = 0, stride = sftl_stride(sftl);
	u32 subblocks = sftl->geo->subblocks;
	u64 first_sequence = records->items[first].stamp & SFTL_SEQUENCE;
	bool base_tags = true, at_base = false, native = false, short_range = false;

	for (i = first; i < end; i++) {
		const struct sftl_record *record = &records->items[i];
		u32 index = i - first, subtype = sftl_flags(record), chunk;
		u32 order = subtype == 4 ? 7 : subtype;
		const u8 *meta, *payload;
		int ret;

		if (!first_sequence || (record->stamp & SFTL_SEQUENCE) != first_sequence + index ||
		    order < previous_order || record->address % sftl->lpp != index % sftl->lpp)
			return -EBADMSG;
		previous_order = order;
		ret = sftl_read_cached(sftl, record->address, &chunk);
		if (ret)
			return ret;
		meta = sftl->oob + chunk * SFTL_META;
		payload = sftl->page + chunk * SFTL_CHUNK;
		if (sftl_stamp(meta) != record->stamp)
			return -EBADMSG;
		if (!index) {
			u32 names = get_unaligned_le32(payload), k;

			if (subtype != 1 || !names || names > SFTL_MAX_CONTEXTS)
				return -EBADMSG;
			at_base = !(record->address % stride) &&
				  get_unaligned_le32(payload + 4) == record->address / stride;
			for (k = 0; k < names; k++) {
				u32 block = get_unaligned_le32(payload + 4 + k * 4);

				if (!block || block >= subblocks ||
				    !test_bit(block, sftl->reserved) || test_bit(block, named))
					return -EBADMSG;
				__set_bit(block, named);
			}
		}
		if (!test_bit(record->address / stride, named))
			return -EBADMSG;
		if (index < sftl->lpp && subtype == 1) {
			base_tags &= apple_sftl_native_context_tag_lpp(subblocks, sftl->lpp, index, meta);
			if (index == sftl->lpp - 1) {
				if (!at_base || !base_tags ||
				    get_unaligned_le32(payload + SFTL_CHUNK - 4) != subblocks)
					return -EBADMSG;
				native = true;
			}
		}
		if (native && !apple_sftl_native_context_tag_lpp(subblocks, sftl->lpp, index, meta))
			return -EBADMSG;
		if (native && subtype == 3) {
			ret = sftl_load_block_roles(sftl, meta, payload, true);
			if (ret)
				return ret;
		}
		if (subtype == 4) {
			ret = sftl_load_ranges(sftl, payload, &cursor, &short_range);
			if (ret)
				return ret;
			map_records++;
		}
	}

	/* cxtNextBatch pads the measured native map in groups of 64. Coverage
	 * alone can become complete many pages before the final batch does.
	 */
	if (cursor != sftl->geo->lpages || !map_records ||
	    (native && map_records % sftl->geo->map_batch)) {
		dev_dbg(sftl->ppn->dev,
			"context covers %u logical pages in %u records (native %d); profile expects %u in batches of %u\n",
			cursor, map_records, native, sftl->geo->lpages, sftl->geo->map_batch);
		if (short_range)
			return -EBADMSG;
		*short_map = cursor < sftl->geo->lpages;
		/* A partial program or a native aggregate that lost its tail does
		 * not establish the next safe write sequence. Recover for reads.
		 */
		if (native || records->items[end - 1].address % sftl->lpp != sftl->lpp - 1)
			sftl->context_degraded = true;
		return -ENODATA;
	}
	sftl->native_context = native;
	return 0;
}

/* Losing the first lane while retiring an old context also loses its base
 * header. The selected checkpoint can still identify the physical block as
 * reserved. Accept only older native records at their original page offsets,
 * with whole-lane erasure or an erased tail on each surviving lane.
 */
static bool sftl_journal_meta(const struct apple_sftl *sftl, const u8 *meta);

static int sftl_check_context_remnant(struct apple_sftl *sftl, u32 block, u64 selected,
				      u64 checkpoint)
{
	u32 streams = hweight16(sftl->lanes[block]), pos, j;
	u16 ended = 0;
	u64 base = 0;
	bool reused, other;

	if (!streams)
		return -EBADMSG;
	for (pos = 0; pos < streams * sftl->geo->pages; pos++) {
		u16 lane = BIT(pos % streams);
		unsigned int chunk;
		int ret;

		if (!(pos % SFTL_PREFETCH))
			sftl_prefetch_block(sftl, block, pos, streams * sftl->geo->pages - pos);
		ret = sftl_read_address(sftl, block * sftl_stride(sftl) + pos * sftl->lpp, &chunk);

		if (ret) {
			if (ret == -EBADMSG)
				return ret;
			/* This site's unread contents cannot establish a writable
			 * medium. The complete checkpoint still serves reads.
			 */
			sftl->context_degraded = true;
			return 0;
		}
		if (sftl_erased(sftl->oob, sftl->osize)) {
			if (!sftl_erased(sftl->page, sftl->psize))
				return -EBADMSG;
			ended |= lane;
			continue;
		}
		if (ended & lane)
			return -EBADMSG;
		/*
		 * A former context site that iOS erased at boot and then filled
		 * with user data is a data block, and the journal replays it.
		 * Only the saved role still says context.
		 */
		if (!pos && sftl->geo->stale_context_role &&
		    (sftl->oob[0] == 1 || sftl->oob[0] == 2))
			return 0;
		if (!pos && (!get_unaligned_le32(sftl->page) ||
		    get_unaligned_le32(sftl->page) > SFTL_MAX_CONTEXTS ||
		    get_unaligned_le32(sftl->page + 4) != block ||
		    get_unaligned_le32(sftl->page + sftl->psize - 4) != sftl->geo->subblocks)) {
			if (!sftl->geo->degrade_remnants)
				return -EBADMSG;
			/* A block that holds journal data newer than the checkpoint
			 * was erased and reused after it: the role table is older
			 * than the journal, and replay already owns the block. Any
			 * other page that is not older than the selected generation,
			 * a newer context above all, could hold a save this loader
			 * cannot see.
			 */
			reused = other = false;
			for (j = 0; j < sftl->lpp; j++) {
				const u8 *meta = sftl->oob + SFTL_META * j;
				u64 sequence = sftl_sequence(meta);

				if (sftl_erased(meta, SFTL_META))
					continue;
				if ((meta[0] == 1 || meta[0] == 2) && sequence > checkpoint &&
				    sftl_journal_meta(sftl, meta)) {
					reused = true;
					continue;
				}
				if (sequence >= selected)
					return -EBADMSG;
				other = true;
			}
			if (reused && other)
				return -EBADMSG;
			if (reused)
				return 0;
			/* A 16 GB unit that ran iOS 9.3.5 can keep a context block
			 * of an earlier format, that the selected checkpoint does
			 * not use. Reads need nothing from it, but nothing proves
			 * that it is safe to reuse or erase.
			 */
			sftl->context_degraded = true;
			return 0;
		}
		for (j = 0; j < sftl->lpp; j++) {
			const u8 *meta = sftl->oob + SFTL_META * j;
			u32 offset = sftl->lpp * pos + j;
			u64 sequence = sftl_sequence(meta);

			if (!apple_sftl_native_context_tag_lpp(sftl->geo->subblocks, sftl->lpp, offset, meta) ||
			    sequence <= offset ||
			    sequence >= selected || (base && sequence - offset != base))
				return -EBADMSG;
			base = sequence - offset;
		}
	}
	if (base)
		sftl->context_degraded = true;
	return 0;
}

static void sftl_mark_mapped(struct apple_sftl *sftl, unsigned long *blocks);

static int sftl_context(struct apple_sftl *sftl, const u8 *heads, struct sftl_records *journal)
{
	struct sftl_records records = {};
	DECLARE_BITMAP(gapped, SFTL_MAX_SUBBLOCKS) = {};
	DECLARE_BITMAP(named, SFTL_MAX_SUBBLOCKS);
	u16 pending[SFTL_MAX_CONTEXTS];
	u32 count = 0, block, at, i, first = 0, end, chunk, oldest;
	u32 stride = sftl_stride(sftl), subblocks = sftl->geo->subblocks;
	bool degraded, short_map;
	int ret = -EBADMSG;

	for (block = 1; block < subblocks; block++) {
		if (heads[block * SFTL_META] != 0x1f)
			continue;
		if (count == SFTL_MAX_CONTEXTS)
			goto out;
		pending[count++] = block;
		__set_bit(block, sftl->reserved);
	}
	for (at = 0; at < count; at++) {
		u16 blank_lanes = 0, populated = 0;
		u32 position, pages, lanes, filled = 0;
		bool gap = false;

		block = pending[at];
		/* iOS 9 on 8 KiB media names the previous context block after a
		 * checkpoint, and can already have erased it and written newer user
		 * data there. That block holds no context; the journal replays it.
		 * It stays reserved so the name check below still holds.
		 */
		if (sftl->geo->reused_names &&
		    (heads[block * SFTL_META] == 1 || heads[block * SFTL_META] == 2))
			continue;
		lanes = hweight16(sftl->lanes[block]);
		pages = lanes * sftl->geo->pages;
		if (!pages) {
			ret = -EBADMSG;
			goto out;
		}
		for (position = 0; position < pages; position++) {
			u16 lane = BIT(position % lanes);
			bool empty = false;

			if (!(position % SFTL_PREFETCH))
				sftl_prefetch_block(sftl, block, position, pages - position);
			ret = sftl_read_address(sftl, block * stride + position * sftl->lpp, &chunk);
			if (ret)
				goto out;
			if (sftl_erased(sftl->oob, sftl->osize)) {
				ret = sftl_erased(sftl->page, sftl->psize) ? 0 : -EBADMSG;
				if (ret)
					goto out;
				gap = true;
				blank_lanes |= lane;
				continue;
			}
			if (blank_lanes & lane) {
				ret = -EBADMSG;
				goto out;
			}
			populated |= lane;
			filled = position + 1;
			if (gap)
				__set_bit(block, gapped);
			for (chunk = 0; chunk < sftl->lpp; chunk++) {
				const u8 *meta = sftl->oob + chunk * SFTL_META;
				const u8 *payload = sftl->page + chunk * SFTL_CHUNK;

				if (sftl_erased(meta, SFTL_META)) {
					if (!sftl_erased(payload, SFTL_CHUNK)) {
						ret = -EBADMSG;
						goto out;
					}
					empty = true;
					continue;
				}
				if (empty || meta[0] != 0x1f || !meta[1] || meta[1] > 6) {
					ret = -EBADMSG;
					goto out;
				}
				if (meta[1] == 1 && !chunk) {
					ret = sftl_context_names(sftl, payload, pending, &count);
					if (ret)
						goto out;
				}
				ret = sftl_record_add(&records, sftl_stamp(meta), 0,
						      block * stride + position * sftl->lpp + chunk);
				if (ret)
					goto out;
			}
		}
		if (test_bit(block, gapped) && hweight16(populated) == lanes) {
			ret = -EBADMSG;
			goto out;
		}
		/* Read in full: no programmed page follows the first blank one. */
		if (sftl->known_filled && !test_bit(block, gapped))
			sftl->known_filled[block] = filled;
	}
	ret = -EBADMSG;
	if (!records.count)
		goto out;
	sort(records.items, records.count, sizeof(*records.items), sftl_record_compare, NULL);
	/* An interrupted lane-by-lane retirement can leave older fragments
	 * without their base. They cannot provide a recovery root.
	 */
	for (oldest = 0; oldest < records.count; oldest++) {
		const struct sftl_record *r = &records.items[oldest];

		if (sftl_flags(r) == 1 && !(r->address % sftl->lpp))
			break;
		if (!test_bit(r->address / stride, gapped))
			goto out;
	}
	if (oldest == records.count)
		goto out;
	for (i = 1; i < records.count; i++)
		if (!sftl_record_compare(&records.items[i - 1], &records.items[i]))
			goto out;
	for (end = records.count; end > oldest; end = first) {
		first = end - 1;
		while (first > oldest && (sftl_flags(&records.items[first]) != 1 ||
				 records.items[first].address % sftl->lpp))
			first--;
		memset(named, 0, sizeof(named));
		degraded = sftl->context_degraded;
		short_map = false;
		ret = sftl_decode_generation(sftl, &records, first, end, named, &short_map);
		if (!ret)
			break;
		if (ret != -ENODATA)
			goto out;
		sftl_clear_runs(sftl);
		/* Only the newest save, cut before its map was whole: 12H321
		 * loads the previous one and erases this one's site at boot.
		 */
		if (sftl->geo->torn_context_loses && end == records.count && short_map) {
			sftl->context_degraded = degraded;
			sftl->torn_first = records.items[first].stamp & SFTL_SEQUENCE;
			sftl->torn_last = records.items[end - 1].stamp & SFTL_SEQUENCE;
			for (i = first; i < end; i++)
				__set_bit(records.items[i].address / stride, sftl->torn_sites);
		}
	}
	if (end == oldest) {
		ret = -EBADMSG;
		goto out;
	}
	/*
	 * A cut save's site that the selected base also names, but where that
	 * base has no page (the second site 13G36 named and left unused, which
	 * the cut save had taken), is still the cut site: it is erased too.
	 */
	for (i = first; i < end; i++)
		__clear_bit(records.items[i].address / stride, sftl->torn_sites);
	if (bitmap_weight(named, SFTL_MAX_SUBBLOCKS) == 2)
		for_each_set_bit(block, named, SFTL_MAX_SUBBLOCKS)
			if (block != records.items[first].address / stride)
				sftl->base_spare = block;
	sftl_mark_mapped(sftl, sftl->checkpoint_used);
	/* A native base names this save's capacity, not the previous
	 * generation. The old base may have disappeared with its first lane.
	 */
	if (sftl->native_context) {
		u32 checked = 0;
		u64 selected = records.items[first].stamp & SFTL_SEQUENCE;

		for (block = 0; block < subblocks; block++) {
			if (sftl->roles[block] != SFTL_CONTEXT)
				continue;
			if (test_bit(block, sftl->checkpoint_used) || test_bit(block, sftl->vfl_reserved)) {
				ret = -EBADMSG;
				goto out;
			}
			if (test_bit(block, sftl->unknown_lane_flags))
				sftl->context_degraded = true;
			if (test_bit(block, sftl->reserved) && !test_bit(block, gapped))
				continue;
			__set_bit(block, sftl->reserved);
			/* Bound additional full-block checks on unfamiliar media. */
			if (++checked > SFTL_MAX_CONTEXTS) {
				sftl->context_degraded = true;
				continue;
			}
			ret = sftl_check_context_remnant(sftl, block, selected,
							 records.items[end - 1].stamp & SFTL_SEQUENCE);
			if (ret)
				goto out;
		}
	}
	for (i = 0; i < records.count; i++) {
		block = records.items[i].address / stride;
		if (test_bit(block, gapped)) {
			if (i >= first || (sftl->native_context ?
			    sftl->roles[block] != SFTL_CONTEXT : !test_bit(block, named))) {
				ret = -EBADMSG;
				goto out;
			}
			sftl->context_degraded = true;
		}
	}
	/* Only the selected generation can establish a data role. Canonical
	 * block tables from an older fallback can still veto initial allocation.
	 */
	for (i = 0; sftl->native_context && !sftl->context_degraded && i < first; i++) {
		const struct sftl_record *r = &records.items[i];
		const u8 *meta;
		u32 start;

		if (sftl_flags(r) != 3)
			continue;
		ret = sftl_read_address(sftl, r->address, &chunk);
		if (ret)
			goto out;
		meta = sftl->oob + chunk * SFTL_META;
		if (sftl_stamp(meta) != r->stamp) {
			ret = -EBADMSG;
			goto out;
		}
		start = get_unaligned_le16(meta + 8);
		if (start < subblocks && !(start % (SFTL_CHUNK / 8)) &&
		    apple_sftl_native_context_tag_lpp(subblocks, sftl->lpp,
						      2 * sftl->lpp + start / (SFTL_CHUNK / 8), meta))
			sftl_load_block_roles(sftl, meta, sftl->page + chunk * SFTL_CHUNK, false);
	}
	/* Retain the selected generation's opaque records for later snapshots. */
	for (i = first; i < end; i++) {
		const struct sftl_record *record = &records.items[i];

		if (sftl_flags(record) == 4)
			continue;
		ret = sftl_record_add(&sftl->context, record->stamp, record->key, record->address);
		if (ret)
			goto out;
	}
	/* Keep every possible fallback out of the erase path. */
	if (!first && end == records.count)
		sftl->checkpoint_start = records.items[0].stamp & SFTL_SEQUENCE;
	sftl->checkpoint_sequence = records.items[end - 1].stamp & SFTL_SEQUENCE;
	sftl->sequence = sftl->checkpoint_sequence;
	if (end < records.count) {
		/* Account for observed context sequences in normal journal order.
		 * Only their own IDs may bridge a gap between two data records.
		 */
		records.count -= end;
		memmove(records.items, records.items + end, records.count * sizeof(*records.items));
		*journal = records;
		records.items = NULL;
	}
	ret = 0;
out:
	kvfree(records.items);
	return ret;
}

static bool sftl_user_epoch_valid(const struct apple_sftl *sftl, const u8 *meta, u64 sequence)
{
	u32 user_epoch = get_unaligned_le32(meta + 12);

	/* Relocation restamps the weave sequence and retains the original user epoch. */
	if (meta[0] == 1 && !meta[1] && get_unaligned_le32(meta + 8) < sftl->geo->lpages)
		return user_epoch <= sequence >> 16;
	/* So does a garbage-collection move on the 32 GB layout (sftl_32gb). */
	if (sftl->geo->moved_epochs && meta[0] == 1 && meta[1] == 1 &&
	    get_unaligned_le32(meta + 8) < sftl->geo->lpages)
		return user_epoch <= sequence >> 16;
	return user_epoch == sequence >> 16;
}

static bool sftl_journal_meta(const struct apple_sftl *sftl, const u8 *meta)
{
	u64 sequence = sftl_sequence(meta);

	if (sftl->geo->type_lba_records) {
		u32 key = get_unaligned_le32(meta + 8);

		return sftl_erased(meta, SFTL_META) ||
			((meta[0] == 1 || meta[0] == 2) &&
			 (key < sftl->geo->lpages || key >= SFTL_PAD));
	}

	/* Native subtype-1 data covered by the checkpoint can retain an
	 * earlier user epoch. On 16 GB media allow the same shape in replay:
	 * a move has a new sequence but can retain the original user epoch.
	 */
	if (meta[0] == 1 && meta[1] == 1 &&
	    (sequence <= sftl->checkpoint_sequence || sftl->geo->older_epoch_subtype1) &&
	    get_unaligned_le32(meta + 8) < sftl->geo->disk_pages)
		return get_unaligned_le32(meta + 12) <= sequence >> 16;

	/* iOS 9 writes its hidden tail pages (past the exported disk) as type 2
	 * with flag 1, seen on a 16 GB P105 after a large write. They map nothing
	 * the disk shows; replay maps them out of sight like any hidden page.
	 */
	if (sftl->geo->hidden_tail_type2 && meta[0] == 2 && meta[1] == 1 &&
	    get_unaligned_le32(meta + 8) >= sftl->geo->disk_pages &&
	    get_unaligned_le32(meta + 8) < sftl->geo->lpages)
		return sftl_user_epoch_valid(sftl, meta, sequence);

	/* iOS 9 also writes a TRIM record as type 2 with flag 1 (a 16 GB P105
	 * showed the tag three times, each 79 or 95 sequences below its
	 * checkpoint and followed by ordinary records in the same open block).
	 * The epoch must equal the sequence's, as for every type-2 record.
	 * If replay encounters one above the checkpoint, it consumes the
	 * sequence without applying the unverified payload.
	 */
	if (sftl->geo->hidden_tail_type2 && meta[0] == 2 && meta[1] == 1 &&
	    get_unaligned_le32(meta + 8) == SFTL_TRIM)
		return get_unaligned_le32(meta + 12) == sequence >> 16;

	return sftl_erased(meta, SFTL_META) ||
		((meta[0] == 1 || meta[0] == 2) &&
		 sftl_user_epoch_valid(sftl, meta, sequence) &&
		 (meta[0] == 1 ? meta[1] <= 1 : meta[1] == 0));
}

static int sftl_add_journal(const struct apple_sftl *sftl, struct sftl_records *journal,
			    const u8 *meta, u32 address, u64 checkpoint)
{
	u64 sequence = sftl_sequence(meta);

	if (sequence <= checkpoint || sftl_erased(meta, SFTL_META))
		return 0;
	if (!sftl_journal_meta(sftl, meta))
		return -EBADMSG;
	return sftl_record_add(journal, sftl_stamp(meta), get_unaligned_le32(meta + 8), address);
}

/*
 * Cascadia's give_up_torn, at load: a program that failed or was cut off
 * can leave a page whose metadata is not a record, or an erased status
 * over programmed bytes. Only the last programmed page of an open block
 * may be such a page; what it held was never acknowledged or was written
 * again elsewhere with higher sequences. Remember where its sequences
 * began. Read errors and unknown statuses still stop recovery.
 */
static int sftl_note_torn(struct apple_sftl *sftl, u32 block, u64 after)
{
	if (test_bit(block, sftl->torn) || sftl->nr_torn == SFTL_FAIL_MAX)
		return -EBADMSG;
	__set_bit(block, sftl->torn);
	sftl->torn_after[sftl->nr_torn++] = after;
	return 0;
}

/*
 * A torn page's four sequences may be missing after the given sequence. On a
 * layout that leaves torn blocks in place, one whose records end before the
 * loaded checkpoint (a newer save was made since) hides nothing and reserves
 * nothing.
 */
static bool sftl_take_torn(struct apple_sftl *sftl, u64 last)
{
	u32 i;

	for (i = 0; i < sftl->nr_torn; i++)
		if (sftl->torn_after[i] <= last &&
		    !(sftl->geo->torn_in_place && sftl->torn_after[i] &&
		      sftl->torn_after[i] < sftl->checkpoint_sequence)) {
			sftl->torn_after[i] = U64_MAX;
			return true;
		}
	return false;
}

/* Read a page of an open block; one retry after a provider error. */
static int sftl_read_open(struct apple_sftl *sftl, u32 address, unsigned int *chunk)
{
	int ret = sftl_read_address(sftl, address, chunk);

	if (ret && ret != -ENOMEM && ret != -ERANGE)
		ret = sftl_read_address(sftl, address, chunk);
	return ret;
}

static int sftl_remember_user_seq(struct apple_sftl *sftl, u32 block, const u8 *footer, u32 runs)
{
	struct apple_sftl_layout layout;

	if (!sftl->native_context ||
	    !apple_sftl_layout_for(sftl->geo->subblocks, sftl->lpp, &layout) ||
	    sftl->context.count != layout.opaque_records ||
	    sftl_flags(&sftl->context.items[sftl->lpp - 1]) != 1)
		return 0;
	if (!sftl->closed_user_seq) {
		sftl->closed_user_seq = kvzalloc(SFTL_MAX_SUBBLOCKS * sizeof(*sftl->closed_user_seq),
						  GFP_NOIO);
		if (!sftl->closed_user_seq)
			return -ENOMEM;
	}
	apple_sftl_summarize_user_seq(&sftl->closed_user_seq[block], footer, runs);
	return 0;
}

static int sftl_footer(struct apple_sftl *sftl, const u8 *head, u32 block,
		       u32 pages, struct sftl_records *journal, u64 *floor)
{
	u8 footer_meta[16];
	u8 *footer;
	u32 chunks, span, index, position = 0, relative_end = 0;
	u64 base;
	unsigned int chunk;
	bool terminated = false;
	int ret;

	memcpy(footer_meta, sftl->oob, sizeof(footer_meta));
	base = sftl_sequence(footer_meta);
	chunks = get_unaligned_le16(footer_meta + 12);
	span = get_unaligned_le32(footer_meta + 8);
	if (chunks < sftl->lpp || chunks > 32 || chunks % sftl->lpp || footer_meta[1] >> 1 != chunks ||
	    get_unaligned_le16(footer_meta + 14) != 0xffff ||
	    base != sftl_sequence(head) || !span || base + span > SFTL_SEQUENCE + 1)
		return -EBADMSG;
	*floor = max(*floor, base + span - 1);
	if (base + span - 1 <= sftl->checkpoint_sequence) {
		/* A block can start with a TRIM record (type 2): where tokens
		 * retire, it is closed data like any other.
		 */
		if ((head[0] == 1 || (head[0] == 2 && sftl->geo->retire_tokens)) &&
		    base && base + span - 1 < sftl->checkpoint_start)
			__set_bit(block, sftl->old_closed);
		return 0;
	}
	footer = kmalloc(chunks * SFTL_CHUNK, GFP_KERNEL);
	if (!footer)
		return -ENOMEM;
	for (index = 0; index < chunks / sftl->lpp; index++) {
		ret = sftl_read_address(sftl, block * sftl_stride(sftl) +
					(pages - chunks / sftl->lpp + index) * sftl->lpp, &chunk);
		if (ret)
			goto out;
		for (chunk = 0; chunk < sftl->lpp; chunk++)
			if (memcmp(footer_meta, sftl->oob + chunk * SFTL_META, SFTL_META)) {
				ret = -EBADMSG;
				goto out;
			}
		memcpy(footer + index * sftl->psize, sftl->page, sftl->psize);
	}
	for (index = 0; index < chunks * SFTL_CHUNK; index += 16) {
		u32 relative = get_unaligned_le32(footer + index);
		u32 key = get_unaligned_le32(footer + index + 8);
		u32 length = get_unaligned_le32(footer + index + 12), offset;

		if (!length) {
			terminated = true;
			break;
		}
		if (relative < relative_end || length > U32_MAX - relative ||
		    base + relative + length > SFTL_SEQUENCE + 1 ||
		    length > pages * sftl->lpp - chunks - position) {
			ret = -EBADMSG;
			goto out;
		}
		relative_end = relative + length;
		for (offset = 0; offset < length; offset++, position++) {
			u64 sequence = base + relative + offset;
			u32 actual_key = key >= 0xffff0000 ? key : key + offset;
			u32 address = block * sftl_stride(sftl) + position;
			u8 meta[16];

			if (sequence <= sftl->checkpoint_sequence)
				continue;
			if (key < 0xffff0000 && actual_key < key) {
				ret = -EBADMSG;
				goto out;
			}
			if (actual_key == SFTL_TRIM) {
				ret = sftl_read_address(sftl, address, &chunk);
				if (ret)
					goto out;
				memcpy(meta, sftl->oob + chunk * SFTL_META, sizeof(meta));
				/* sftl_add_journal() checks the flag and epoch. */
				if (meta[0] != 2 || sftl_sequence(meta) != sequence ||
				    get_unaligned_le32(meta + 8) != SFTL_TRIM) {
					ret = -EBADMSG;
					goto out;
				}
			} else {
				meta[0] = 1;
				meta[1] = head[1];
				put_unaligned_le64(sequence << 16 | get_unaligned_le16(meta), meta);
				put_unaligned_le32(actual_key, meta + 8);
				if (!meta[1] && actual_key < sftl->geo->lpages)
					memcpy(meta + 12, footer + index + 4, sizeof(u32));
				else
					put_unaligned_le32(sequence >> 16, meta + 12);
			}
			ret = sftl_add_journal(sftl, journal, meta, address, sftl->checkpoint_sequence);
			if (ret)
				goto out;
		}
	}
	if (!terminated || position != pages * sftl->lpp - chunks) {
		ret = -EBADMSG;
		goto out;
	}
	/* 12H321 summaries can count their own chunks after the last run. The
	 * sequences belong to the summary and to no record of another block.
	 * Media whose context is native (13G36, iOS 9) does not: there the
	 * next block's first page carries those sequences, as a 16 GB P105
	 * on iOS 9.3.5 shows, so the summary takes none of them.
	 */
	if (sftl->geo->summary_sequences && !sftl->native_context &&
	    span == relative_end + chunks) {
		u32 address = block * sftl_stride(sftl) + pages * sftl->lpp - chunks, k;

		for (k = 0; k < chunks; k++) {
			u64 sequence = base + relative_end + k;

			if (sequence <= sftl->checkpoint_sequence)
				continue;
			ret = sftl_record_add(journal, (u64)0x1c << 56 | sequence, U32_MAX,
					      address + k);
			if (ret)
				goto out;
		}
	}
	ret = sftl_remember_user_seq(sftl, block, footer, index / SFTL_META);
out:
	kfree(footer);
	return ret;
}

static bool sftl_partial_footer(struct apple_sftl *sftl, const u8 *head,
				u32 position, u32 pages, u64 span)
{
	const u8 *meta = sftl->oob;
	unsigned int chunk;

	if (position < pages - sftl_footer_chunks(sftl) / sftl->lpp ||
	    meta[0] != 0x1c || meta[1] != sftl_footer_chunks(sftl) * 2 ||
	    sftl_sequence(meta) != sftl_sequence(head) ||
	    get_unaligned_le32(meta + 8) != span ||
	    get_unaligned_le16(meta + 12) != sftl_footer_chunks(sftl) ||
	    get_unaligned_le16(meta + 14) != 0xffff)
		return false;
	for (chunk = 1; chunk < sftl->lpp; chunk++)
		if (memcmp(meta, sftl->oob + chunk * SFTL_META, SFTL_META))
			return false;
	return true;
}

/* A Linux block may close across an observed checkpoint save. For a torn
 * suffix, admit only the exact sequence IDs actually read from context OOB.
 * The leading portion of journal is sorted until all data has been gathered.
 */
static bool sftl_context_gap(const struct apple_sftl *sftl, const struct sftl_records *journal,
			     u32 nr_context, u64 first, u64 next)
{
	u32 low = 0, high = nr_context;
	u64 count = next - first;

	if (first == (sftl->context.items[0].stamp & SFTL_SEQUENCE) &&
	    next == sftl->checkpoint_sequence + 1)
		return true;
	if (count > nr_context)
		return false;
	while (low < high) {
		u32 mid = low + (high - low) / 2;

		if ((journal->items[mid].stamp & SFTL_SEQUENCE) < first)
			low = mid + 1;
		else
			high = mid;
	}
	return count && count <= nr_context - low &&
		(journal->items[low].stamp & SFTL_SEQUENCE) == first &&
		(journal->items[low + count - 1].stamp & SFTL_SEQUENCE) == next - 1;
}

/* The first sequence of the block that holds a record: the order iOS
 * replays blocks in.
 */
static u64 sftl_record_head(const struct apple_sftl *sftl, const u8 *heads,
			    const struct sftl_record *record)
{
	return sftl_sequence(heads + record->address / sftl_stride(sftl) * SFTL_META);
}

static bool sftl_record_after(const struct apple_sftl *sftl, const u8 *heads,
			      const struct sftl_record *a, const struct sftl_record *b)
{
	u64 head_a = sftl_record_head(sftl, heads, a), head_b = sftl_record_head(sftl, heads, b);

	return head_a > head_b || (head_a == head_b && a->address > b->address);
}

/*
 * Records that share a sequence are put in the order iOS replays them:
 * by the first sequence of their block, then by position in it, so the
 * later block's record is applied last. sort() is not stable; the runs
 * are short, so an insertion pass over the sorted array is enough.
 */
static void sftl_order_equal(const struct apple_sftl *sftl, const u8 *heads,
			     struct sftl_records *journal)
{
	u32 i, j;

	for (i = 1; i < journal->count; i++) {
		struct sftl_record record = journal->items[i];
		u64 sequence = record.stamp & SFTL_SEQUENCE;

		for (j = i; j && (journal->items[j - 1].stamp & SFTL_SEQUENCE) == sequence &&
			    sftl_record_after(sftl, heads, &journal->items[j - 1], &record); j--)
			journal->items[j] = journal->items[j - 1];
		journal->items[j] = record;
	}
}

static int sftl_journal(struct apple_sftl *sftl, const u8 *heads, struct sftl_records *journal)
{
	u64 floor = sftl->checkpoint_sequence, expected = floor + 1;
	u32 nr_context = journal->count;
	u32 block, position, i, pages, stride = sftl_stride(sftl);
	unsigned int chunk;
	int ret;

	for (block = 1; block < sftl->geo->subblocks; block++) {
		const u8 *head = heads + block * SFTL_META;
		bool complete_prefix = true, partial_footer = false, torn = false;
		u32 addresses[SFTL_PREFETCH], ahead, n = 0;

		/* Read the next data blocks' last pages ahead, as one command. */
		for (ahead = block; !((block - 1) % SFTL_PREFETCH) && ahead < sftl->geo->subblocks &&
		     ahead < block + SFTL_PREFETCH; ahead++) {
			const u8 *h = heads + ahead * SFTL_META;

			if ((h[0] != 1 && h[0] != 2) ||
			    (sftl->warm && sftl->warm->known && test_bit(ahead, sftl->warm->known_tail)))
				continue;
			pages = hweight16(sftl->lanes[ahead]) * sftl->geo->pages;
			if (pages)
				addresses[n++] = ahead * stride + (pages - 1) * sftl->lpp;
		}
		sftl_prefetch(sftl, addresses, n);
		bool blank_seen = false, hole = false;
		u64 base = sftl_sequence(head), next = base, last = 0;
		u32 filled = 0;

		if (head[0] != 1 && head[0] != 2)
			continue;
		pages = hweight16(sftl->lanes[block]) * sftl->geo->pages;
		/* Only its OOB decides between a summary, a full block of
		 * records and an open block. A targeted reload takes the OOB
		 * this writer knows; a summary newer than the checkpoint is
		 * still read from the media by sftl_footer().
		 */
		if (sftl->warm && sftl->warm->known && test_bit(block, sftl->warm->known_tail)) {
			memcpy(sftl->oob, sftl->warm->known_tails + block * sftl->osize, sftl->osize);
			sftl->cached_page = U32_MAX;
			ret = 0;
		} else {
			ret = sftl_read_open(sftl, block * stride + (pages - 1) * sftl->lpp, &chunk);
			if (ret && ret != -EBADMSG)
				goto out;
			if (!ret && sftl->known_tails) {
				memcpy(sftl->known_tails + block * sftl->osize, sftl->oob, sftl->osize);
				__set_bit(block, sftl->known_tail);
			}
		}
		if (!ret && sftl->oob[0] == 0x1c) {
			ret = sftl_footer(sftl, head, block, pages, journal, &floor);
			if (ret)
				goto out;
			continue;
		}
		/* A full block of records needs a summary. A last page that is
		 * torn is found by the scan below.
		 */
		if (!ret && !sftl_erased(sftl->oob, sftl->osize)) {
			for (chunk = 0; chunk < sftl->lpp; chunk++)
				if (!sftl_journal_meta(sftl, sftl->oob + chunk * SFTL_META))
					break;
			if (chunk == sftl->lpp) {
				ret = -EBADMSG;
				goto out;
			}
		}
		for (position = 0; position < pages; position++) {
			bool erased, records;

			if (!(position % SFTL_PREFETCH))
				sftl_prefetch_block(sftl, block, position, pages - position);
			ret = sftl_read_open(sftl, block * stride + position * sftl->lpp, &chunk);
			if (ret && ret != -EBADMSG)
				goto out;
			erased = !ret && sftl_erased(sftl->oob, sftl->osize);
			if (erased && !sftl_erased(sftl->page, sftl->psize))
				ret = -EBADMSG;
			/* How far the open block is programmed, for a targeted reload. */
			if (erased && !ret) {
				blank_seen = true;
			} else {
				hole |= blank_seen;
				filled = position + 1;
			}
			records = !ret && !erased && sftl->oob[0] != 0x1c;
			for (chunk = 0; records && chunk < sftl->lpp; chunk++)
				if (!sftl_journal_meta(sftl, sftl->oob + chunk * SFTL_META))
					ret = -EBADMSG;
			/* Nothing may follow a torn page in its block. */
			if (torn && (ret || !erased)) {
				ret = -EBADMSG;
				goto out;
			}
			if (ret) {
				ret = sftl_note_torn(sftl, block, last);
				if (ret)
					goto out;
				torn = true;
				complete_prefix = false;
				continue;
			}
			for (chunk = 0; records && chunk < sftl->lpp; chunk++)
				last = max(last, sftl_sequence(sftl->oob + chunk * SFTL_META));
			if (position < pages - sftl_footer_chunks(sftl) / sftl->lpp) {
				for (chunk = 0; chunk < sftl->lpp; chunk++) {
					const u8 *meta = sftl->oob + chunk * SFTL_META;
					u64 sequence = sftl_sequence(meta);

					if (meta[0] != 1 || meta[1] || sequence < next ||
					    !sftl_user_epoch_valid(sftl, meta, sequence))
						complete_prefix = false;
					/* A checkpoint occupies its own sequence numbers between pages. */
					if (complete_prefix && sequence > next &&
					    (!position || chunk || !sftl_context_gap(sftl, journal,
										   nr_context, next, sequence)))
						complete_prefix = false;
					next = sequence + 1;
				}
			}
			/* A closing footer may follow a checkpoint that consumed
			 * sequences between two data pages in the same block. Match
			 * its span to the observed data, including that interval.
			 */
			if (sftl->oob[0] == 0x1c) {
				if (!complete_prefix ||
				    !sftl_partial_footer(sftl, head, position, pages,
							 next - base)) {
					ret = -EBADMSG;
					goto out;
				}
				partial_footer = true;
				continue;
			}
			if (partial_footer && !sftl_erased(sftl->oob, sftl->osize)) {
				ret = -EBADMSG;
				goto out;
			}
			for (chunk = 0; chunk < sftl->lpp; chunk++) {
				ret = sftl_add_journal(sftl, journal, sftl->oob + chunk * SFTL_META,
						       block * stride + position * sftl->lpp + chunk,
						       sftl->checkpoint_sequence);
				if (ret)
					goto out;
			}
		}
		if (sftl->known_filled && !hole)
			sftl->known_filled[block] = filled;
	}
	sort(journal->items, journal->count, sizeof(*journal->items), sftl_record_compare, NULL);
	if (sftl->geo->equal_sequences)
		sftl_order_equal(sftl, heads, journal);
	for (i = 0; i < journal->count; i++) {
		const struct sftl_record *record = &journal->items[i];
		const struct sftl_record *prev = i ? &journal->items[i - 1] : NULL;
		u64 sequence = record->stamp & SFTL_SEQUENCE;

		ret = -EBADMSG;
		if (sequence == expected + sftl->lpp && sftl_take_torn(sftl, expected - 1))
			expected = sequence;
		if (sftl->geo->equal_sequences && prev &&
		    sequence == (prev->stamp & SFTL_SEQUENCE))
			sftl->nr_equal++;
		else if (sequence != expected++)
			goto out;
		/* Context and summary chunks, and padding, map nothing. */
		if (sftl_kind(record) == 0x1f || sftl_kind(record) == 0x1c ||
		    record->key == SFTL_PAD)
			continue;
		if (sftl_kind(record) == 2 && record->key == SFTL_TRIM) {
			const u8 *payload;

			__set_bit(record->address / sftl_stride(sftl), sftl->trim_pinned);

			/* Flag 1 may mark a relocated TRIM. Applying its
			 * unverified payload could discard newer data; a
			 * missed TRIM leaves data in filesystem-free LBAs.
			 */
			if (sftl_flags(record) == 1)
				continue;
			ret = sftl_read_address(sftl, record->address, &chunk);
			if (ret)
				goto out;
			ret = -EBADMSG;
			if (sftl_stamp(sftl->oob + chunk * SFTL_META) != record->stamp ||
			    get_unaligned_le32(sftl->oob + chunk * SFTL_META + 8) != record->key)
				goto out;
			payload = sftl->page + chunk * SFTL_CHUNK;
			ret = sftl_apply_trim(sftl, payload);
			if (ret)
				goto out;
		} else {
			ret = sftl_replace(sftl, record->key, 1, record->address);
			if (ret)
				goto out;
		}
		sftl->sequence = sequence;
	}
	sftl->journal_sequence = expected - 1;
	/* A torn page after the last record keeps its sequences reserved. */
	if (sftl_take_torn(sftl, sftl->journal_sequence) && floor <= sftl->journal_sequence + sftl->lpp)
		sftl->journal_sequence += sftl->lpp;
	sftl->sequence = max(sftl->journal_sequence, floor);
	ret = 0;
out:
	return ret;
}

static void sftl_mark_mapped(struct apple_sftl *sftl, unsigned long *blocks)
{
	struct rb_node *node;
	u32 block;

	for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
		struct sftl_run *run = rb_entry(node, struct sftl_run, node);
		u32 end;

		if (run->provider == SFTL_UNMAPPED)
			continue;
		end = (run->provider + run->end - run->start - 1) / sftl_stride(sftl);
		for (block = run->provider / sftl_stride(sftl); block <= end; block++)
			__set_bit(block, blocks);
	}
}

/* The load's classification of one block's first page into heads. */
static int sftl_scan_head(struct apple_sftl *sftl, u32 block, u8 *heads)
{
	unsigned int chunk;
	int ret;

	memset(heads + block * SFTL_META, 0xff, SFTL_META);
	__clear_bit(block, sftl->candidates);
	ret = sftl_read_open(sftl, block * sftl_stride(sftl), &chunk);
	/* Retired by the package: it holds nothing, and the writer keeps off. */
	if (ret == -ENXIO) {
		if (!test_and_set_bit(block, sftl->package_retired))
			dev_info(sftl->ppn->dev, "block %u: retired by the package\n", block);
		return 0;
	}
	if (ret && ret != -EBADMSG)
		return ret;
	/* A torn first page is scanned as an open block with no records. */
	if (ret || (sftl_erased(sftl->oob, sftl->osize) &&
		    !sftl_erased(sftl->page, sftl->psize))) {
		memset(heads + block * SFTL_META, 0, SFTL_META);
		heads[block * SFTL_META] = 1;
		return 0;
	}
	if (sftl_erased(sftl->oob, sftl->osize)) {
		__set_bit(block, sftl->candidates);
	} else if (sftl->oob[0] == 0x1f || sftl->oob[0] == 1 || sftl->oob[0] == 2) {
		memcpy(heads + block * SFTL_META, sftl->oob, SFTL_META);
	} else {
		dev_warn(sftl->ppn->dev, "block %u: first page of unknown kind %#04x\n",
			 block, sftl->oob[0]);
		return -EOPNOTSUPP;
	}
	return 0;
}

/*
 * A full load reads the VFL and every block's first page, then the context
 * and the journal. A targeted reload (warm) runs the same context and
 * journal code, but takes the VFL, the heads, the last pages' OOB and every
 * page past a block's programmed prefix from what the live writer @warm has
 * proven; it reads @refresh's heads and everything else from the media, and
 * any refreshed head that differs from what the writer knows fails it.
 */
static int sftl_load(struct apple_ppn *provider, const struct apple_sftl *warm,
		     const u32 *refresh, unsigned int nr_refresh, struct apple_sftl **out)
{
	struct apple_sftl *sftl;
	const struct sftl_geometry *geo = NULL;
	struct sftl_records journal = {};
	const char *step = "the VFL";
	u8 *heads;
	u32 block, i;
	int ret;

	if (!out)
		return -EINVAL;
	*out = NULL;
	if (!provider || !provider->ops || !provider->ops->read_page)
		return -EOPNOTSUPP;
	for (block = 0; block < ARRAY_SIZE(sftl_geometries); block++) {
		const struct sftl_geometry *g = sftl_geometries[block];

		if (provider->buses == g->buses && provider->caus == g->caus &&
		    provider->blocks == g->blocks && provider->pages == g->pages &&
		    (provider->page_size ? provider->page_size : APPLE_PPN_PAGE_SIZE) ==
		    g->lpp * SFTL_CHUNK)
			geo = g;
	}
	if (!geo) {
		dev_warn(provider->dev,
			 "no layout for %u buses of %u CAUs, %u blocks of %u pages\n",
			 provider->buses, provider->caus, provider->blocks, provider->pages);
		return -EOPNOTSUPP;
	}
	if (warm && (!warm->known || warm->profile != geo))
		return -EOPNOTSUPP;
	sftl = kzalloc(sizeof(*sftl), GFP_KERNEL);
	if (!sftl)
		return -ENOMEM;
	sftl->ppn = provider;
	sftl->profile = geo;
	sftl->medium = *geo;
	sftl->geo = &sftl->medium;
	geo = sftl->geo;
	sftl->lpp = geo->lpp;
	sftl->psize = geo->lpp * SFTL_CHUNK;
	sftl->osize = geo->lpp * SFTL_META;
	sftl->runs = RB_ROOT;
	sftl->append_block = U32_MAX;
	sftl->next_candidate = 1;
	sftl->spare = U32_MAX;
	sftl->site = U32_MAX;
	sftl->site_spare = U32_MAX;
	sftl->base_spare = U32_MAX;
	sftl->cached_page = U32_MAX;
	sftl->warm = warm;
	mutex_init(&sftl->lock);
	sftl->live_refs = kvcalloc(geo->blocks, sizeof(*sftl->live_refs), GFP_KERNEL);
	sftl->page = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);	/* the largest page */
	heads = kcalloc(geo->blocks, SFTL_META, GFP_KERNEL);
	if (!warm) {
		sftl->known_tails = kvmalloc_array(geo->blocks, sftl->osize, GFP_KERNEL);
		sftl->known_filled = kvmalloc_array(geo->blocks, sizeof(u16), GFP_KERNEL);
	}
	if (!sftl->live_refs || !sftl->page || !heads ||
	    (!warm && (!sftl->known_tails || !sftl->known_filled))) {
		ret = -ENOMEM;
		goto failed;
	}
	memset(heads, 0xff, geo->blocks * SFTL_META);
	if (warm) {
		step = "the block scan";
		/* Under the writer's lock: its read-ahead buffers are free to use. */
		sftl->prefetch = warm->prefetch;
		sftl->prefetch_borrowed = true;
		sftl_prefetch_drop(sftl);
		/* The writer never changes the VFL (apple_sftl_rotate_vfl clears known). */
		sftl->vfl_source = warm->vfl_source;
		sftl->vfl_degraded = warm->vfl_degraded;
		memcpy(sftl->lanes, warm->lanes, sizeof(sftl->lanes));
		memcpy(sftl->vfl_reserved, warm->vfl_reserved, sizeof(sftl->vfl_reserved));
		memcpy(sftl->unknown_lane_flags, warm->unknown_lane_flags,
		       sizeof(sftl->unknown_lane_flags));
		bitmap_copy(sftl->package_retired, warm->package_retired, SFTL_MAX_BLOCKS);
		memcpy(heads, warm->known_heads, geo->blocks * SFTL_META);
		bitmap_copy(sftl->candidates, warm->known_blank_head, SFTL_MAX_BLOCKS);
		for (i = 0; i < nr_refresh; i++) {
			block = refresh[i];
			if (!block || block >= geo->subblocks || !sftl->lanes[block])
				continue;
			ret = sftl_scan_head(sftl, block, heads);
			if (ret)
				goto failed;
			if (memcmp(heads + block * SFTL_META, warm->known_heads + block * SFTL_META,
				   SFTL_META) ||
			    test_bit(block, sftl->candidates) != test_bit(block, warm->known_blank_head)) {
				ret = -ESTALE;
				goto failed;
			}
		}
	} else {
		memset(sftl->known_filled, 0xff, geo->blocks * sizeof(u16));
		ret = sftl_vfl(sftl);
		if (ret)
			goto failed;
		step = "the block scan";
		for (block = 1, i = 1; block < geo->subblocks; block++) {
			if (!sftl->lanes[block])
				continue;
			/* Each first page past the last read-ahead: read ahead again. */
			if (block >= i) {
				u32 addresses[SFTL_PREFETCH], n = 0;

				for (i = block; i < geo->subblocks && n < SFTL_PREFETCH; i++)
					if (sftl->lanes[i])
						addresses[n++] = i * sftl_stride(sftl);
				sftl_prefetch(sftl, addresses, n);
			}
			ret = sftl_scan_head(sftl, block, heads);
			if (ret)
				goto failed;
		}
		bitmap_copy(sftl->known_blank_head, sftl->candidates, SFTL_MAX_BLOCKS);
	}
	step = "the context";
	ret = sftl_context(sftl, heads, &journal);
	if (ret)
		goto failed;
	sftl_rebuild_live_refs(sftl);
	/* A map entry superseded by journal replay still belongs to the saved map. */
	step = "the journal";
	ret = sftl_journal(sftl, heads, &journal);
	if (ret)
		goto failed;
	/* Publish counters derived from the final replayed map. */
	sftl_rebuild_live_refs(sftl);
	kvfree(journal.items);
	if (warm) {
		kfree(heads);
		sftl->warm = NULL;
		sftl_prefetch_drop(sftl);
	} else {
		sftl->known_heads = heads;
		sftl->known = true;
	}
	*out = sftl;
	return 0;
failed:
	if (ret != -ENOMEM)
		dev_warn(provider->dev,
			 "layout of %u buses of %u CAUs, %u blocks: reading %s failed (%d)\n",
			 geo->buses, geo->caus, geo->blocks, step, ret);
	kvfree(journal.items);
	kfree(heads);
	sftl->warm = NULL;
	sftl_prefetch_drop(sftl);
	apple_sftl_free(sftl);
	return ret;
}

int apple_sftl_load(struct apple_ppn *provider, struct apple_sftl **out)
{
	return sftl_load(provider, NULL, NULL, 0, out);
}
EXPORT_SYMBOL_GPL(apple_sftl_load);

void apple_sftl_free(struct apple_sftl *sftl)
{
	if (!sftl)
		return;
	sftl_clear_runs(sftl);
	kvfree(sftl->footer);
	kvfree(sftl->stage);
	kvfree(sftl->move);
	kvfree(sftl->context.items);
	kvfree(sftl->closed_user_seq);
	kvfree(sftl->live_refs);
	kfree(sftl->known_heads);
	kvfree(sftl->known_tails);
	kvfree(sftl->known_filled);
	if (!sftl->prefetch_borrowed)
		sftl_prefetch_free(sftl->prefetch);
	kfree(sftl->page);
	kfree(sftl);
}
EXPORT_SYMBOL_GPL(apple_sftl_free);

int apple_sftl_read(struct apple_sftl *sftl, u32 logical_page, u8 *data)
{
	struct sftl_run *run;
	unsigned int chunk;
	u32 address;
	const u8 *meta;
	int ret = 0;

	if (!sftl || !data || logical_page >= sftl->geo->lpages)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	run = sftl_find(sftl, logical_page);
	if (!run) {
		ret = -EBADMSG;
		goto failed;
	}
	if (run->provider == SFTL_UNMAPPED) {
		memset(data, 0, SFTL_CHUNK);
		goto out;
	}
	address = run->provider + logical_page - run->start;
	ret = sftl_read_cached(sftl, address, &chunk);
	if (ret)
		goto failed;
	meta = sftl->oob + chunk * SFTL_META;
	if ((meta[0] != 1 && meta[0] != 2) || get_unaligned_le32(meta + 8) != logical_page) {
		ret = -EBADMSG;
		goto failed;
	}
	memcpy(data, sftl->page + chunk * SFTL_CHUNK, SFTL_CHUNK);
	goto out;
failed:
	sftl->failed = true;
out:
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_read);

/*
 * The block layer names the logical pages a request will read next; their
 * physical pages are read ahead in one command where the provider can. The
 * reads themselves still go through apple_sftl_read() and its checks.
 */
void apple_sftl_prefetch(struct apple_sftl *sftl, const u32 *logical, unsigned int count)
{
	u32 addresses[SFTL_PREFETCH], previous = U32_MAX;
	unsigned int i, n = 0;

	if (!sftl || !logical || count < 2 || !sftl->ppn->ops->read_pages)
		return;
	mutex_lock(&sftl->lock);
	for (i = 0; i < count && n < SFTL_PREFETCH && !sftl->failed; i++) {
		struct sftl_run *run;
		u32 address;

		if (logical[i] >= sftl->geo->lpages)
			break;
		run = sftl_find(sftl, logical[i]);
		if (!run || run->provider == SFTL_UNMAPPED)
			continue;
		address = run->provider + logical[i] - run->start;
		if (address / sftl->lpp == previous)
			continue;
		previous = address / sftl->lpp;
		addresses[n++] = address;
	}
	if (!sftl->failed)
		sftl_prefetch(sftl, addresses, n);
	mutex_unlock(&sftl->lock);
}
EXPORT_SYMBOL_GPL(apple_sftl_prefetch);

/* Caller holds sftl->lock. Every candidate is checked in full before use. */
static int sftl_erase_verified(struct apple_sftl *sftl, u32 block, unsigned long deadline);

static int sftl_writer_prepare(struct apple_sftl *sftl)
{
	u32 block;

	if (sftl->vfl_degraded || sftl->context_degraded || !sftl->geo->writer)
		return -EROFS;
	if (sftl->writer_prepared)
		return 0;
	if (sftl->journal_sequence != sftl->sequence)
		return -EOPNOTSUPP;
	if (!sftl->ppn->ops->program_page)
		return -EROFS;
	sftl->footer = kvzalloc(SFTL_FOOTER_BYTES, GFP_KERNEL);
	sftl->stage = kvmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	sftl->move = kvmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	if (!sftl->footer || !sftl->stage || !sftl->move)
		return -ENOMEM;
	for (block = 0; block < sftl->geo->blocks; block++)
		if (test_bit(block, sftl->reserved) || test_bit(block, sftl->vfl_reserved) ||
		    block >= sftl->geo->subblocks)
			__set_bit(block, sftl->used);
	__set_bit(0, sftl->used);
	/* Move live data out of torn blocks before the first new write, or,
	 * where the native FTL leaves them in place, never write to them.
	 */
	for_each_set_bit(block, sftl->torn, sftl->geo->blocks) {
		__set_bit(block, sftl->used);
		__set_bit(block, sftl->abandoned);
		if (!sftl->geo->torn_in_place)
			sftl->evacuate = true;
	}
	for_each_set_bit(block, sftl->trim_pinned, sftl->geo->blocks)
		__set_bit(block, sftl->used);
	/* A save cut short loses to the previous one; 12H321 erases its site
	 * at boot (0x80dd07ac), so do that before anything else is written.
	 */
	if (sftl->ppn->ops->erase_block && !bitmap_empty(sftl->torn_sites, SFTL_MAX_BLOCKS)) {
		/* Nothing may follow the cut save: its sequences go with it. */
		if (sftl->journal_sequence != sftl->torn_last || sftl->sequence != sftl->torn_last ||
		    sftl->torn_first <= sftl->checkpoint_sequence)
			return -EOPNOTSUPP;
		for_each_set_bit(block, sftl->torn_sites, sftl->geo->blocks) {
			int ret;

			__set_bit(block, sftl->used);
			ret = sftl_erase_verified(sftl, block, jiffies + SFTL_CLAIM_TIMEOUT);
			if (ret) {
				sftl->failed = true;
				return ret;
			}
			sftl->wear[block]++;
			dev_info(sftl->ppn->dev,
				 "erased block %u, an incomplete save the previous one replaces\n",
				 block);
		}
		/* 12H321 resumes after the highest data end, not past the cut save. */
		sftl->sequence = sftl->torn_first - 1;
		sftl->journal_sequence = sftl->sequence;
	}
	sftl->writer_prepared = true;
	return 0;
}

/* Caller holds the live map lock or owns an unpublished cold loader. */
static void sftl_copy_map(struct apple_sftl *sftl, struct apple_sftl_snapshot *snapshot)
{
	struct rb_node *node;
	u32 i = 0;

	for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
		const struct sftl_run *run = rb_entry(node, struct sftl_run, node);

		snapshot->runs[i++] = (struct apple_sftl_extent) {
			.logical = run->start, .length = run->end - run->start,
			.provider = run->provider,
		};
	}
	snapshot->nr_runs = sftl->nr_runs;
	snapshot->subblocks = sftl->geo->subblocks;
	snapshot->lpp = sftl->lpp;
	snapshot->sequence = sftl->sequence;
	snapshot->journal_sequence = sftl->journal_sequence;
	snapshot->checkpoint_sequence = sftl->checkpoint_sequence;
}

/* Verify the native summary against every chunk it describes.  A cold loader
 * can skip old footers, but their claimed sequence ceiling alone cannot
 * authorize erase. Unknown record kinds remain on media.
 */
static int sftl_verify_closed(struct apple_sftl *sftl, struct apple_sftl_gc_block *victim,
			      unsigned long deadline, bool relocate)
{
	u32 first = victim->block * sftl_stride(sftl), capacity = sftl_slots(sftl, victim->lanes);
	u32 chunks, span, i, position = 0, previous_end = 0;
	unsigned int chunk;
	u8 trailer[SFTL_META];
	bool token;
	u64 base;
	int ret;

	ret = sftl_read_address(sftl, first + capacity - sftl->lpp, &chunk);
	if (ret)
		return ret;
	memcpy(trailer, sftl->oob, SFTL_META);
	chunks = get_unaligned_le16(trailer + 12);
	span = get_unaligned_le32(trailer + 8);
	base = sftl_sequence(trailer);
	if (trailer[0] != 0x1c || chunks < sftl->lpp || chunks > SFTL_FOOTER_CHUNKS ||
	    chunks % sftl->lpp || trailer[1] >> 1 != chunks ||
	    (sftl->native_context && ((trailer[1] & 1) || sftl->block_flags[victim->block] != trailer[1])) ||
	    get_unaligned_le16(trailer + 14) != 0xffff || !base || !span ||
	    base + span - 1 >= sftl->checkpoint_start)
		return -EOPNOTSUPP;
	for (i = 0; i < chunks; i += sftl->lpp) {
		ret = sftl_read_address(sftl, first + capacity - chunks + i, &chunk);
		if (ret)
			return ret;
		for (chunk = 0; chunk < sftl->lpp; chunk++)
			if (memcmp(sftl->oob + chunk * SFTL_META, trailer, SFTL_META))
				return -EBADMSG;
		memcpy(sftl->footer + i * SFTL_CHUNK, sftl->page, sftl->psize);
	}
	for (i = 0; i < chunks * SFTL_CHUNK; i += SFTL_META) {
		const u8 *entry = sftl->footer + i;
		u32 relative = get_unaligned_le32(entry), high = get_unaligned_le32(entry + 4);
		u32 key = get_unaligned_le32(entry + 8), length = get_unaligned_le32(entry + 12);
		u32 j;

		if (!length) {
			if (position != capacity - chunks)
				return -EBADMSG;
			victim->last_sequence = base + span - 1;
			victim->footer_chunks = chunks;
			return 0;
		}
		if ((!position && relative) || relative < previous_end || relative >= span ||
		    length > span - relative || length > capacity - chunks - position)
			return -EBADMSG;
		token = sftl->geo->retire_tokens && !relocate &&
			(key == SFTL_PAD || key == SFTL_TRIM);
		if (!token && (key >= sftl->geo->lpages || length > sftl->geo->lpages - key))
			return -EOPNOTSUPP;
		for (j = 0; j < length; j++, position++) {
			u64 seq = base + relative + j;
			const u8 *meta;

			if (!(position % sftl->lpp)) {
				if (time_after_eq(jiffies, deadline))
					return -ETIMEDOUT;
				if (!(position % (SFTL_PREFETCH * sftl->lpp)))
					sftl_prefetch_block(sftl, victim->block, position / sftl->lpp,
							    (capacity - position) / sftl->lpp);
				ret = sftl_read_address(sftl, first + position, &chunk);
				if (ret)
					return ret;
			}
			meta = sftl->oob + (position % sftl->lpp) * SFTL_META;
			/* Below the checkpoint a pad or TRIM changes no mapping. */
			if (token) {
				if ((meta[0] != 1 && meta[0] != 2) || sftl_sequence(meta) != seq ||
				    get_unaligned_le32(meta + 8) != key)
					return -EBADMSG;
				continue;
			}
			/* 12H321's block scan (s_btoc_read) takes a record by type and
			 * LBA; the maps, not the epochs, prove the block unreferenced.
			 */
			if (sftl->geo->type_lba_records && !relocate) {
				if ((meta[0] != 1 && meta[0] != 2) || sftl_sequence(meta) != seq ||
				    get_unaligned_le32(meta + 8) != key + j)
					return -EBADMSG;
				continue;
			}
			/* Recognized native classes outside this operation are ineligible. */
			if ((meta[0] == 2 && !meta[1]) ||
			    (relocate && meta[0] == 1 && meta[1] == 1))
				return -EOPNOTSUPP;
			if (meta[0] != 1 || meta[1] > 1 ||
			    sftl_sequence(meta) != seq || !sftl_user_epoch_valid(sftl, meta, seq) ||
			    get_unaligned_le32(meta + 8) != key + j || high > seq >> 16)
				return -EBADMSG;
			/* Native media also has runs whose summary differs from individual
			 * user epochs. Leave them intact until that encoding is understood.
			 */
			if (get_unaligned_le32(meta + 12) != high)
				return -EOPNOTSUPP;
		}
		previous_end = relative + length;
	}
	return -EBADMSG;
}

static int sftl_block_blank(struct apple_sftl *sftl, u32 block, unsigned long deadline,
			    bool *blank)
{
	u32 capacity = sftl_slots(sftl, sftl->lanes[block]), pos;
	unsigned int chunk;
	int ret;

	*blank = false;
	for (pos = 0; pos < capacity; pos += sftl->lpp) {
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		if (!(pos % (SFTL_PREFETCH * sftl->lpp)))
			sftl_prefetch_block(sftl, block, pos / sftl->lpp,
					    (capacity - pos) / sftl->lpp);
		ret = sftl_read_address(sftl, block * sftl_stride(sftl) + pos, &chunk);
		if (ret)
			return ret;
		if (!sftl_erased(sftl->page, sftl->psize) ||
		    !sftl_erased(sftl->oob, sftl->osize))
			return 0;
	}
	*blank = true;
	sftl_known_blank_block(sftl, block);
	return 0;
}

static int sftl_blank_ends(struct apple_sftl *sftl, u32 block, bool *blank)
{
	u32 capacity = sftl_slots(sftl, sftl->lanes[block]);
	u32 ring = hweight16(sftl->lanes[block]) * sftl->lpp;
	u32 pos;
	unsigned int chunk;
	int ret;

	*blank = false;
	if (!ring || capacity < ring)
		return 0;
	for (pos = 0; pos < ring; pos += sftl->lpp) {
		ret = sftl_read_address(sftl, block * sftl_stride(sftl) + pos, &chunk);
		if (ret)
			return ret;
		if (!sftl_erased(sftl->page, sftl->psize) ||
		    !sftl_erased(sftl->oob, sftl->osize))
			return 0;
	}
	for (pos = capacity - ring; pos < capacity; pos += sftl->lpp) {
		ret = sftl_read_address(sftl, block * sftl_stride(sftl) + pos, &chunk);
		if (ret)
			return ret;
		if (!sftl_erased(sftl->page, sftl->psize) ||
		    !sftl_erased(sftl->oob, sftl->osize))
			return 0;
	}
	*blank = true;
	return 0;
}

/*
 * What the writer may never change on any layout, from the medium itself:
 * block zero, every block past the superblocks the VFL header counts (and,
 * where it counts more, past the profile's, whose tail the provider keeps),
 * the blocks its member list keeps for the VFL and those whose first page
 * the package reports retired. Programs and erases pass here last, whatever
 * chose the block, and a provider needs no block numbers of its own.
 */
static bool sftl_block_protected(const struct apple_sftl *sftl, u32 block)
{
	return !block || block >= sftl->geo->subblocks ||
	       block >= sftl->profile->subblocks ||
	       test_bit(block, sftl->vfl_reserved) ||
	       test_bit(block, sftl->package_retired);
}

static bool sftl_closed_candidate(struct apple_sftl *sftl, u32 block)
{
	return sftl->checkpoint_start && test_bit(block, sftl->old_closed) &&
		!sftl_block_protected(sftl, block) &&
		(!sftl->native_context || sftl->roles[block] == SFTL_CLOSED_DATA ||
		 sftl->roles[block] == SFTL_DIRTY_FREE) &&
		!test_bit(block, sftl->reserved) && !test_bit(block, sftl->vfl_reserved) &&
		!test_bit(block, sftl->unknown_lane_flags) &&
		!test_bit(block, sftl->trim_pinned);
}

static bool sftl_retired_candidate(struct apple_sftl *sftl, u32 block)
{
	return !sftl->vfl_degraded && !sftl->context_degraded &&
		(!sftl->native_context || sftl->roles[block] == SFTL_DIRTY_FREE) &&
		sftl_closed_candidate(sftl, block) && !test_bit(block, sftl->checkpoint_used);
}

/* The core reads the erased block back itself: a provider that reports a
 * false success must not hand out a block that is not blank.
 */
static int sftl_erase_verified(struct apple_sftl *sftl, u32 block, unsigned long deadline)
{
	unsigned int lane;
	bool blank, at_once;
	int ret;

	if (sftl_block_protected(sftl, block))
		return -EPERM;
	sftl->cached_page = U32_MAX;
	sftl_prefetch_drop(sftl);
	/* Both buses at once where the provider can, each lane as erase_block. */
	at_once = sftl->ppn->ops->erase_lanes && sftl->geo->lanes <= 4;
	if (at_once) {
		ret = time_after_eq(jiffies, deadline) ? -ETIMEDOUT :
		      sftl->ppn->ops->erase_lanes(sftl->ppn->priv, block, sftl->lanes[block],
						  deadline);
		if (ret) {
			sftl->known = false;
			return ret;
		}
	}
	for (lane = 0; !at_once && lane < sftl->geo->lanes; lane++) {
		if (!(sftl->lanes[block] & BIT(lane)))
			continue;
		if (time_after_eq(jiffies, deadline))
			ret = -ETIMEDOUT;
		else
			ret = sftl->ppn->ops->erase_block(sftl->ppn->priv, lane & 1, lane >> 1,
							  block);
		if (ret) {
			/* Some lanes may be erased: nothing about the block is known. */
			sftl->known = false;
			return ret;
		}
	}
	ret = sftl_block_blank(sftl, block, deadline, &blank);
	if (!ret && blank) {
		__set_bit(block, sftl->erased);
		__set_bit(block, sftl->wiped);
	} else
		sftl->known = false;
	return ret ? ret : (blank ? 0 : -EBADMSG);
}

static bool sftl_native_data_site(const struct apple_sftl *sftl, u32 block)
{
	return !sftl->native_context || (block < sftl->geo->vfl_first &&
					 !test_bit(block, sftl->unknown_lane_flags));
}

/* A blank block sftl_take_blank may open, whether or not it is in use. */
static bool sftl_blank_site(const struct apple_sftl *sftl, u32 block)
{
	return test_bit(block, sftl->candidates) &&
	       !sftl_block_protected(sftl, block) &&
	       !sftl_block_has_live_mapping(sftl, block) &&
	       sftl_native_data_site(sftl, block) &&
	       !(sftl->native_context && (sftl->roles[block] != SFTL_CLEAN_FREE ||
					  test_bit(block, sftl->fallback_occupied))) &&
	       !(sftl->checkpoint_ops && test_bit(block, sftl->checkpoint_used)) &&
	       !test_bit(block, sftl->trim_pinned) && sftl->lanes[block];
}

/* A dirty-free block sftl_reuse_blank_dirty may probe, erase and reuse. */
static bool sftl_dirty_free_site(const struct apple_sftl *sftl, u32 block)
{
	return sftl->roles[block] == SFTL_DIRTY_FREE &&
	       !sftl_block_protected(sftl, block) &&
	       sftl->lanes[block] && sftl->wear[block] != 0xffff &&
	       !test_bit(block, sftl->reserved) &&
	       !test_bit(block, sftl->vfl_reserved) &&
	       !test_bit(block, sftl->unknown_lane_flags) &&
	       !test_bit(block, sftl->checkpoint_used) &&
	       !test_bit(block, sftl->old_closed) &&
	       !sftl_block_has_live_mapping(sftl, block);
}

static bool sftl_blank_reuse(const struct apple_sftl *sftl)
{
	return sftl->geo->blank_dirty_first && sftl->native_context &&
	       !sftl->vfl_degraded && !sftl->context_degraded &&
	       sftl->ppn->ops->erase_block;
}

/*
 * Blank DIRTY_FREE (role 9) superblocks hold no live pages and are erased
 * before reuse, leaving iOS's native CLEAN_FREE pool alone. iOS still lists
 * such a block as dirty-free when it next replays the journal, so this is
 * the first choice only on a layout whose iOS is known to find the data
 * there (blank_dirty_first). The others take clean blocks first and reuse
 * verified retired ones when those run out, as before.
 */
static int sftl_reuse_blank_dirty(struct apple_sftl *sftl, u32 *claimed,
				  unsigned long deadline)
{
	u32 block, best;
	bool blank;
	int ret;

	if (!sftl_blank_reuse(sftl))
		return -ENOSPC;
	for (;;) {
		best = U32_MAX;
		for (block = 1; block < sftl->geo->vfl_first; block++) {
			if (test_bit(block, sftl->used) ||
			    (best != U32_MAX && sftl->wear[block] >= sftl->wear[best]) ||
			    !sftl_dirty_free_site(sftl, block))
				continue;
			best = block;
		}
		if (best == U32_MAX)
			return -ENOSPC;
		__set_bit(best, sftl->used);
		ret = sftl_blank_ends(sftl, best, &blank);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
		if (!blank)
			continue;
		ret = sftl_erase_verified(sftl, best, deadline);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
		sftl->roles[best] = SFTL_CLEAN_FREE;
		sftl->wear[best]++;
		dev_info(sftl->ppn->dev, "reclaimed blank dirty-free block %u (wear %u)\n",
			 best, sftl->wear[best]);
		*claimed = best;
		return 0;
	}
}

static int sftl_reload(struct apple_sftl *sftl, const u32 *refresh, unsigned int nr_refresh,
		       struct apple_sftl **cold, bool *targeted);

static int sftl_reclaim_retired(struct apple_sftl *sftl, u32 *claimed,
				unsigned long deadline)
{
	struct apple_sftl_snapshot active = {}, saved = {};
	struct apple_sftl *cold = NULL;
	size_t active_bytes, cold_bytes;
	u32 block, first_read = sftl->media_reads, reads = 0;
	ktime_t start = ktime_get();
	bool targeted = false;
	int ret = -ENOSPC;

	if (!sftl->ppn->ops->erase_block ||
	    (sftl->native_context &&
	     (!sftl->checkpoint_ops || !sftl->checkpoint_ops->account_retired)))
		return -ENOSPC;
	/* The top physical blocks can contain native bootstrap members. */
	for (block = 1; block < sftl->geo->vfl_first; block++) {
		struct apple_sftl_gc_block victim = {
			.block = block, .lanes = sftl->lanes[block], .closed = true,
		};

		if (test_bit(block, sftl->used) || sftl_block_has_live_mapping(sftl, block) ||
		    !sftl_retired_candidate(sftl, block) || test_bit(block, sftl->unverified))
			continue;
		if (sftl->native_context && sftl->wear[block] == 0xffff)
			continue;
		if (!cold) {
			/* The media's own replay, which apple_sftl_gc_plan_retired()
			 * compares with the live map: targeted when the writer knows
			 * the media, so it reads the context and what was written
			 * since the save, not every block's head.
			 */
			ret = sftl_reload(sftl, NULL, 0, &cold, &targeted);
			if (cold)
				reads += cold->media_reads;
			if (ret)
				break;
			active_bytes = array_size(sftl->nr_runs, sizeof(*active.runs));
			cold_bytes = array_size(cold->nr_runs, sizeof(*saved.runs));
			if (active_bytes > SFTL_GC_MAP_BYTES || cold_bytes > SFTL_GC_MAP_BYTES) {
				ret = -ENOMEM;
				break;
			}
			active.runs = kvzalloc(active_bytes, GFP_KERNEL);
			saved.runs = kvzalloc(cold_bytes, GFP_KERNEL);
			if (!active.runs || !saved.runs) {
				ret = -ENOMEM;
				break;
			}
			sftl_copy_map(sftl, &active);
			sftl_copy_map(cold, &saved);
		}
		if (!sftl_retired_candidate(cold, block) ||
		    cold->checkpoint_start != sftl->checkpoint_start ||
		    cold->native_context != sftl->native_context ||
		    (sftl->native_context && (cold->wear[block] != sftl->wear[block] ||
					      cold->block_flags[block] != sftl->block_flags[block])) ||
		    cold->lanes[block] != victim.lanes) {
			ret = -EBADMSG;
			break;
		}
		ret = sftl_verify_closed(sftl, &victim, deadline, false);
		/* A summary these checks cannot account for stays on the media,
		 * for iOS to collect; nothing was changed. Skip it this session.
		 */
		if (sftl->geo->type_lba_records && (ret == -EBADMSG || ret == -EOPNOTSUPP)) {
			__set_bit(block, sftl->unverified);
			ret = -ENOSPC;
			continue;
		}
		if (!ret)
			ret = apple_sftl_gc_plan_retired(&active, &saved, &victim,
							  cold->checkpoint_start);
		if (!ret && sftl->native_context)
			ret = sftl->checkpoint_ops->account_retired(sftl->checkpoint_priv, block,
					sftl->wear[block], sftl->wear[block] + 1, APPLE_SFTL_PREPARE_RETIRED);
		if (ret == -EOPNOTSUPP) {
			ret = -ENOSPC;
			continue;
		}
		if (ret)
			break;
		__set_bit(block, sftl->used);
		ret = sftl_erase_verified(sftl, block, deadline);
		if (!ret && sftl->native_context)
			ret = sftl->checkpoint_ops->account_retired(sftl->checkpoint_priv, block,
					sftl->wear[block], sftl->wear[block] + 1, APPLE_SFTL_FINISH_RETIRED);
		if (ret) {
			/* A partial erase or failed accounting leaves reuse unproved. */
			sftl->failed = true;
			break;
		}
		if (sftl->native_context) {
			sftl->roles[block] = SFTL_CLEAN_FREE;
			sftl->wear[block]++;
		}
		sftl->reclaimed++;
		dev_info(sftl->ppn->dev,
			 "reclaimed retired block %u (wear %u) in %lld ms, %s check, %u reads\n",
			 block, sftl->wear[block], ktime_ms_delta(ktime_get(), start),
			 targeted ? "targeted" : "full", sftl->media_reads - first_read + reads);
		*claimed = block;
		break;
	}
	kvfree(saved.runs);
	kvfree(active.runs);
	apple_sftl_free(cold);
	return ret;
}

static int sftl_check_landing(struct apple_sftl *sftl, u32 block, unsigned long deadline)
{
	bool blank;
	int ret;

	/* A cached spare was either positively free or was erased and checked
	 * in this transaction after verifying an ordinary closed donor.
	 */
	if (sftl_block_protected(sftl, block) || !sftl->lanes[block] ||
	    !sftl_native_data_site(sftl, block) ||
	    sftl_block_has_live_mapping(sftl, block) ||
	    (sftl->native_context && sftl->roles[block] != SFTL_CLEAN_FREE &&
	     sftl->roles[block] != SFTL_CLOSED_DATA && sftl->roles[block] != SFTL_DIRTY_FREE) ||
	    test_bit(block, sftl->reserved) || test_bit(block, sftl->vfl_reserved) ||
	    test_bit(block, sftl->checkpoint_used) || test_bit(block, sftl->trim_pinned))
		return -EBADMSG;
	ret = sftl_block_blank(sftl, block, deadline, &blank);
	return ret ? ret : (blank ? 0 : -EBADMSG);
}

static int sftl_take_blank(struct apple_sftl *sftl, u32 *out, unsigned long deadline)
{
	u32 block;
	bool blank;
	int ret;

	while (sftl->next_candidate < sftl->geo->subblocks) {
		block = sftl->next_candidate++;
		if (test_bit(block, sftl->used) || !sftl_blank_site(sftl, block))
			continue;
		__set_bit(block, sftl->used);
		ret = sftl_block_blank(sftl, block, deadline, &blank);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
		if (blank) {
			*out = block;
			return 0;
		}
	}
	return -ENOSPC;
}

static void sftl_open_block(struct apple_sftl *sftl, u32 block)
{
	__set_bit(block, sftl->written);
	sftl->append_block = block;
	sftl->append_capacity = sftl_slots(sftl, sftl->lanes[block]) - sftl_footer_chunks(sftl);
	sftl->append_position = 0;
	sftl->append_base = sftl->sequence + 1;
	sftl->footer_runs = 0;
	memset(sftl->footer, 0, SFTL_FOOTER_BYTES);
}

static int sftl_program_address(struct apple_sftl *sftl, u32 address,
				const u8 *data, const u8 *oob)
{
	unsigned int bus, cau, block, page, chunk;
	int ret;

	ret = sftl_translate(sftl, address, &bus, &cau, &block, &page, &chunk);
	if (ret)
		return ret;
	if (chunk)
		return -EINVAL;
	if (sftl_block_protected(sftl, block))
		return -EPERM;
	/*
	 * Where the provider reads clean by status, a page that reads blank
	 * may still hold data the package called clean (49): a block takes
	 * its first program only right after this writer erased it. Its wear
	 * is not counted here: the block is programmed at once, and the save
	 * lists it by what it holds.
	 */
	if (sftl->ppn->clean_by_status && !(address % sftl_stride(sftl)) &&
	    !test_bit(block, sftl->wiped)) {
		if (!sftl->ppn->ops->erase_block)
			return -EROFS;
		ret = sftl_erase_verified(sftl, block, jiffies + SFTL_CLAIM_TIMEOUT);
		if (ret)
			return ret;
	}
	__clear_bit(block, sftl->wiped);
	sftl->cached_page = U32_MAX;
	sftl_prefetch_drop(sftl);
	ret = sftl->ppn->ops->program_page(sftl->ppn->priv, bus, cau,
					   block, page, data, oob);
	sftl_known_programmed(sftl, address, oob, !ret);
	return ret;
}

/* A short request repeats its final logical page to fill the program unit. */
static void sftl_data_meta(u8 *meta, u64 sequence, u32 logical_page)
{
	put_unaligned_le64(sequence << 16 | 1, meta);
	put_unaligned_le32(logical_page, meta + 8);
	put_unaligned_le32(sequence >> 16, meta + 12);
}

static void sftl_append_summary(struct apple_sftl *sftl, const u8 *meta)
{
	u32 relative = sftl_sequence(meta) - sftl->append_base;
	u32 high = get_unaligned_le32(meta + 12), key = get_unaligned_le32(meta + 8);
	u8 *entry;

	if (sftl->footer_runs) {
		u32 length;

		entry = sftl->footer + (sftl->footer_runs - 1) * SFTL_META;
		length = get_unaligned_le32(entry + 12);
		if (key < 0xffff0000 && get_unaligned_le32(entry + 4) == high &&
		    get_unaligned_le32(entry) + length == relative &&
		    get_unaligned_le32(entry + 8) + length == key) {
			put_unaligned_le32(length + 1, entry + 12);
			return;
		}
	}
	entry = sftl->footer + sftl->footer_runs++ * SFTL_META;
	put_unaligned_le32(relative, entry);
	put_unaligned_le32(high, entry + 4);
	put_unaligned_le32(key, entry + 8);
	put_unaligned_le32(1, entry + 12);
}

static int sftl_snapshot_locked(struct apple_sftl *sftl, size_t max_bytes,
				struct apple_sftl_snapshot **out);

struct sftl_move {
	struct apple_sftl *sftl;
	unsigned long deadline;
};

static int sftl_move_read(void *priv, u32 address, struct apple_sftl_gc_page *page)
{
	struct sftl_move *move = priv;
	struct apple_sftl *sftl = move->sftl;
	unsigned int chunk;
	int ret;

	if (time_after_eq(jiffies, move->deadline))
		return -ETIMEDOUT;
	ret = sftl_read_address(sftl, address, &chunk);
	if (ret)
		return ret;
	memset(page, 0xff, sizeof(*page));
	memcpy(page->data, sftl->page, sftl->psize);
	memcpy(page->oob, sftl->oob, sftl->osize);
	return 0;
}

static int sftl_move_program(void *priv, u32 address, const struct apple_sftl_gc_page *page)
{
	struct sftl_move *move = priv;
	struct apple_sftl *sftl = move->sftl;
	unsigned int chunk;
	int ret;

	if (time_after_eq(jiffies, move->deadline))
		return -ETIMEDOUT;
	if (address != sftl->append_block * sftl_stride(sftl) + sftl->append_position ||
	    sftl->append_position + sftl->lpp > sftl->append_capacity)
		return -ERANGE;
	ret = sftl_program_address(sftl, address, page->data, page->oob);
	if (ret)
		return ret;
	for (chunk = 0; chunk < sftl->lpp; chunk++)
		sftl_append_summary(sftl, page->oob + chunk * SFTL_META);
	sftl->append_position += sftl->lpp;
	return 0;
}

static const struct apple_sftl_gc_io sftl_move_ops = {
	.read = sftl_move_read,
	.program = sftl_move_program,
};

/* Adopt the state independently decoded from media; keep the landing block's
 * verified summary and cursor so subsequent writes can use its free tail.
 */
static void sftl_adopt_checkpoint(struct apple_sftl *sftl, struct apple_sftl *cold)
{
	struct rb_root old_runs = sftl->runs;
	struct sftl_records old_context = sftl->context;
	u32 block;

	sftl->runs = cold->runs;
	cold->runs = old_runs;
	sftl->nr_runs = cold->nr_runs;
	sftl->context = cold->context;
	cold->context = old_context;
	kvfree(sftl->closed_user_seq);
	sftl->closed_user_seq = cold->closed_user_seq;
	cold->closed_user_seq = NULL;
	sftl->sequence = cold->sequence;
	sftl->journal_sequence = cold->journal_sequence;
	sftl->checkpoint_sequence = cold->checkpoint_sequence;
	sftl->checkpoint_start = cold->checkpoint_start;
	sftl->base_spare = cold->base_spare;
	sftl->vfl_source = cold->vfl_source;
	sftl->vfl_degraded = cold->vfl_degraded;
	sftl->context_degraded = cold->context_degraded;
	sftl->native_context = cold->native_context;
	memcpy(sftl->roles, cold->roles, sizeof(sftl->roles));
	memcpy(sftl->block_flags, cold->block_flags, sizeof(sftl->block_flags));
	memcpy(sftl->wear, cold->wear, sizeof(sftl->wear));
	for (block = 0; block < ARRAY_SIZE(sftl->candidates); block++)
		sftl->candidates[block] &= cold->candidates[block];
	memcpy(sftl->fallback_occupied, cold->fallback_occupied, sizeof(sftl->fallback_occupied));
	memcpy(sftl->reserved, cold->reserved, sizeof(sftl->reserved));
	memcpy(sftl->vfl_reserved, cold->vfl_reserved, sizeof(sftl->vfl_reserved));
	memcpy(sftl->checkpoint_used, cold->checkpoint_used, sizeof(sftl->checkpoint_used));
	memcpy(sftl->old_closed, cold->old_closed, sizeof(sftl->old_closed));
	memcpy(sftl->trim_pinned, cold->trim_pinned, sizeof(sftl->trim_pinned));
	memcpy(sftl->unknown_lane_flags, cold->unknown_lane_flags, sizeof(sftl->unknown_lane_flags));
	bitmap_or(sftl->package_retired, sftl->package_retired, cold->package_retired,
		  SFTL_MAX_BLOCKS);
	bitmap_or(sftl->refresh_due, sftl->refresh_due, cold->refresh_due, SFTL_MAX_BLOCKS);
	for (block = 0; block < sftl->geo->blocks; block++)
		if (test_bit(block, sftl->reserved) || test_bit(block, sftl->vfl_reserved) ||
		    test_bit(block, sftl->checkpoint_used) || test_bit(block, sftl->trim_pinned))
			__set_bit(block, sftl->used);
	sftl_rebuild_live_refs(sftl);
	/* A full load's view of the media is fresher than the writer's own. */
	if (cold->known) {
		swap(sftl->known_heads, cold->known_heads);
		swap(sftl->known_tails, cold->known_tails);
		swap(sftl->known_filled, cold->known_filled);
		bitmap_copy(sftl->known_blank_head, cold->known_blank_head, SFTL_MAX_BLOCKS);
		bitmap_copy(sftl->known_tail, cold->known_tail, SFTL_MAX_BLOCKS);
		sftl->known = true;
	}
}

/*
 * Load the media again to check the writer against it. With known media
 * the reload is targeted (sftl_load()): it re-reads @refresh's heads, every
 * page of each context generation, the summaries newer than the checkpoint
 * and every page the writer has not proven blank, and decodes them with
 * the load's own code. If that check fails, a full load decides.
 */
static int sftl_reload(struct apple_sftl *sftl, const u32 *refresh, unsigned int nr_refresh,
		       struct apple_sftl **cold, bool *targeted)
{
	int ret;

	*targeted = false;
	if (sftl->known && sftl->geo->targeted_reload) {
		ret = sftl_load(sftl->ppn, sftl, refresh, nr_refresh, cold);
		if (!ret) {
			*targeted = true;
			return 0;
		}
		if (ret == -ENOMEM)
			return ret;
		dev_warn(sftl->ppn->dev, "targeted reload failed (%d), loading in full\n", ret);
		sftl->known = false;
	}
	return apple_sftl_load(sftl->ppn, cold);
}

/* The native base lists capacity allocated to this generation. Retirement
 * operates on the previous generation's occupied sites independently.
 */
static bool sftl_owns_context_block(struct apple_sftl *sftl, u32 block)
{
	return !sftl->vfl_degraded && !sftl->context_degraded &&
		block && block < sftl->geo->vfl_first && sftl->lanes[block] &&
		!sftl_block_protected(sftl, block) &&
		test_bit(block, sftl->reserved) && !test_bit(block, sftl->vfl_reserved) &&
		!test_bit(block, sftl->unknown_lane_flags) && !test_bit(block, sftl->checkpoint_used);
}

static int sftl_native_sites(struct apple_sftl *sftl, const struct apple_sftl_snapshot *saved,
			     const u32 fresh[2], u32 *retiring, unsigned long deadline)
{
	const u8 *base = saved->opaque[0].data;
	u64 length;
	u32 prior[2], slots, i, j;
	unsigned int chunk;
	bool blank;
	int ret;

	if (get_unaligned_le32(base) != 2 || !sftl->checkpoint_start)
		return -EOPNOTSUPP;
	prior[0] = get_unaligned_le32(base + 4);
	prior[1] = get_unaligned_le32(base + 8);
	if (!apple_sftl_account_context_pair(saved, prior) ||
	    !sftl_owns_context_block(sftl, prior[0]) || !sftl_owns_context_block(sftl, prior[1]) ||
	    sftl->context.items[0].address != prior[0] * sftl_stride(sftl))
		return -EOPNOTSUPP;
	for (i = 0; i < saved->nr_runs; i++) {
		const struct apple_sftl_extent *r = &saved->runs[i];
		u32 end;

		if (r->provider == SFTL_UNMAPPED)
			continue;
		end = (r->provider + r->length - 1) / sftl_stride(sftl);
		for (j = 0; j < 2; j++)
			if ((r->provider / sftl_stride(sftl) <= fresh[j] && fresh[j] <= end) ||
			    (r->provider / sftl_stride(sftl) <= prior[j] && prior[j] <= end))
				return -EBADMSG;
	}
	length = sftl->checkpoint_sequence - sftl->checkpoint_start + 1;
	slots = sftl_slots(sftl, sftl->lanes[prior[0]]);
	if (!length || length > slots || (u32)length % sftl->lpp)
		return -EOPNOTSUPP;
	for (i = 0; i < slots; i += sftl->lpp) {
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		ret = sftl_read_address(sftl, prior[0] * sftl_stride(sftl) + i, &chunk);
		if (ret)
			return ret;
		if (i >= length) {
			if (!sftl_erased(sftl->page, sftl->psize) ||
			    !sftl_erased(sftl->oob, sftl->osize))
				return -EOPNOTSUPP;
			continue;
		}
		for (j = 0; j < sftl->lpp; j++) {
			const u8 *meta = sftl->oob + j * SFTL_META;

			if (meta[0] != 0x1f || !meta[1] || meta[1] > 6 ||
			    sftl_sequence(meta) != sftl->checkpoint_start + i + j)
				return -EOPNOTSUPP;
		}
	}
	/* Require a single occupied old site and check all the fresh capacity
	 * before the first data copy. The unused old reservation is left alone.
	 */
	ret = sftl_block_blank(sftl, prior[1], deadline, &blank);
	if (ret || !blank)
		return ret ? ret : -EOPNOTSUPP;
	for (i = 0; i < 2; i++) {
		ret = sftl_block_blank(sftl, fresh[i], deadline, &blank);
		if (ret || !blank)
			return ret ? ret : -EOPNOTSUPP;
	}
	*retiring = prior[0];
	return 0;
}

static int sftl_context_program(void *priv, u32 address, const struct apple_sftl_gc_page *page)
{
	struct sftl_move *move = priv;

	if (time_after_eq(jiffies, move->deadline))
		return -ETIMEDOUT;
	return sftl_program_address(move->sftl, address, page->data, page->oob);
}

static int sftl_context_stats(void *priv, u32 id, u8 *data, size_t bytes)
{
	struct sftl_move *move = priv;
	struct apple_sftl *sftl = move->sftl;

	if (time_after_eq(jiffies, move->deadline))
		return -ETIMEDOUT;
	return sftl->checkpoint_ops->read_native_stats(sftl->checkpoint_priv, id, data, bytes);
}

/*
 * The stage checks the whole site blank before its first program. A site
 * this writer has erased or scanned and not programmed since is known blank
 * (sftl_hold_site() proved it); only pages it may have programmed are read.
 */
static int sftl_context_read(void *priv, u32 address, struct apple_sftl_gc_page *page)
{
	struct sftl_move *move = priv;
	struct apple_sftl *sftl = move->sftl;
	u32 stride = sftl_stride(sftl), block = address / stride;
	u16 filled;

	if (sftl->known && sftl->geo->targeted_reload && address < sftl_provider(sftl)) {
		filled = sftl->known_filled[block];
		if (filled != SFTL_FILL_UNKNOWN && (address % stride) / sftl->lpp >= filled) {
			memset(page, 0xff, sizeof(*page));
			return 0;
		}
	}
	return sftl_move_read(priv, address, page);
}

static const struct apple_sftl_gc_io sftl_context_io = {
	.read = sftl_context_read,
	.program = sftl_context_program,
	.read_native_stats = sftl_context_stats,
};

static int sftl_reload_plan(struct apple_sftl *sftl, struct apple_sftl_gc *gc,
			    struct apple_sftl **out)
{
	struct apple_sftl_snapshot *snapshot = NULL;
	int ret;

	apple_sftl_free(*out);
	*out = NULL;
	ret = apple_sftl_load(sftl->ppn, out);
	if (ret)
		return ret;
	ret = sftl_snapshot_locked(*out, SFTL_GC_MAP_BYTES, &snapshot);
	if (!ret)
		ret = apple_sftl_gc_recovered(gc, snapshot);
	apple_sftl_snapshot_free(snapshot);
	if (!ret && memcmp(sftl->lanes, (*out)->lanes, sizeof(sftl->lanes)))
		return -EBADMSG;
	return ret;
}

static int sftl_compact(struct apple_sftl *sftl, u32 landing, unsigned long deadline,
			const u32 *fresh)
{
	struct apple_sftl_gc_block destination = {
		.block = landing, .lanes = sftl->lanes[landing], .blank = true,
	};
	struct sftl_move move = { .sftl = sftl, .deadline = deadline };
	struct apple_sftl_checkpoint *image = NULL, *readback = NULL;
	struct apple_sftl_snapshot *before = NULL;
	struct apple_sftl_gc *gc = NULL;
	struct apple_sftl *cold = NULL;
	u32 blocks[SFTL_MAX_CONTEXTS], nr = ARRAY_SIZE(blocks), block, slots, i, retiring = 0;
	int ret = -ENOSPC;

	for (block = 1; block < sftl->geo->vfl_first; block++) {
		struct apple_sftl_gc_block victim = {
			.block = block, .lanes = sftl->lanes[block], .closed = true,
		};

		if (!sftl_closed_candidate(sftl, block) || !test_bit(block, sftl->checkpoint_used) ||
		    (sftl->native_context && sftl->roles[block] != SFTL_CLOSED_DATA))
			continue;
		if (!before) {
			ret = sftl_snapshot_locked(sftl, SFTL_GC_MAP_BYTES, &before);
			if (ret)
				goto out;
		}
		ret = sftl_verify_closed(sftl, &victim, deadline, true);
		if (ret == -EOPNOTSUPP) {
			ret = -ENOSPC;
			continue;
		}
		if (ret)
			goto out;
		ret = apple_sftl_gc_plan(before, &victim, &destination,
					 SFTL_MAX_CONTEXTS * sftl_stride(sftl),
					 SFTL_GC_MAP_BYTES, &gc);
		if (ret == -ENOSPC || ret == -EOVERFLOW) {
			ret = -ENOSPC;
			continue;
		}
		if (ret)
			goto out;
		slots = apple_sftl_gc_copy_chunks(gc);
		/* Keep at least a page for this request, and gain usable capacity. */
		if (!slots || !apple_sftl_gc_has_sequence_room(gc, sftl->lpp) ||
		    slots + sftl->lpp > sftl_slots(sftl, destination.lanes) - sftl_footer_chunks(sftl) ||
		    slots >= sftl_slots(sftl, victim.lanes) - sftl_footer_chunks(sftl)) {
			apple_sftl_gc_free(gc);
			gc = NULL;
			ret = -ENOSPC;
			continue;
		}
		if (sftl->checkpoint_ops->prepare_native) {
			nr = 2;
			memcpy(blocks, fresh, nr * sizeof(*fresh));
			ret = sftl_native_sites(sftl, before, blocks, &retiring, deadline);
			if (!ret)
				ret = apple_sftl_gc_prepare_native(gc, sftl->checkpoint_ops->prepare_native,
						sftl->checkpoint_priv, blocks,
						sftl_slots(sftl, sftl->lanes[blocks[0]]));
		} else {
			ret = sftl->checkpoint_ops->reserve(sftl->checkpoint_priv, blocks, &nr);
		}
		if (ret)
			goto out;
		if (!nr || nr > ARRAY_SIZE(blocks)) {
			ret = -EINVAL;
			goto out;
		}
		for (i = 0; i < nr; i++) {
			u32 k;

			if (!blocks[i] || blocks[i] >= sftl->geo->subblocks || blocks[i] == block ||
			    blocks[i] == landing || test_bit(blocks[i], sftl->trim_pinned) ||
			    (!fresh && !test_bit(blocks[i], sftl->reserved))) {
				ret = -EINVAL;
				goto out;
			}
			for (k = 0; k < i; k++)
				if (blocks[k] == blocks[i]) {
					ret = -EINVAL;
					goto out;
				}
		}
		ret = sftl_check_landing(sftl, landing, deadline);
		if (ret)
			goto failed;
		sftl_open_block(sftl, landing);
		ret = apple_sftl_gc_relocate(gc, &sftl_move_ops, &move);
		if (ret) {
			if (apple_sftl_gc_stage(gc) == APPLE_SFTL_GC_COPY) {
				/* The executor could not start. No page was programmed. */
				sftl->append_block = U32_MAX;
				goto out;
			}
			goto failed;
		}
		if (sftl->checkpoint_ops->prepare_native) {
			ret = apple_sftl_gc_stage_native(gc, blocks[0], sftl->lanes[blocks[0]],
							 &sftl_context_io, &move, &readback);
		} else {
			ret = apple_sftl_gc_checkpoint(gc, blocks, nr, &image);
			if (ret)
				goto failed;
			ret = sftl->checkpoint_ops->install(sftl->checkpoint_priv, image, &readback);
			if (readback == image) {
				readback = NULL;
				ret = -EBADMSG;
			} else if (readback && readback->records == image->records) {
				readback->records = NULL;
				ret = -EBADMSG;
			}
		}
		if (ret)
			goto failed;
		ret = apple_sftl_gc_checkpoint_done(gc, readback);
		if (ret)
			goto failed;
		ret = sftl_reload_plan(sftl, gc, &cold);
		if (ret)
			goto failed;
		if (sftl->checkpoint_ops->prepare_native) {
			/* The new map has now been recovered with the fallback intact.
			 * Verify its physical location and both reservations before
			 * retiring the old context. Reload again before releasing data.
			 */
			if (!cold->native_context || cold->roles[landing] != SFTL_OPEN_DATA ||
			    cold->roles[block] != SFTL_DIRTY_FREE ||
			    cold->context.items[0].address != blocks[0] * sftl_stride(sftl) ||
			    cold->roles[retiring] != SFTL_CONTEXT || !sftl_owns_context_block(cold, retiring) ||
			    !sftl_owns_context_block(cold, blocks[0]) ||
			    !sftl_owns_context_block(cold, blocks[1])) {
				ret = -EBADMSG;
				goto failed;
			}
			ret = sftl_erase_verified(sftl, retiring, deadline);
			if (ret)
				goto failed;
			/* The persisted table precedes retirement. Reconcile only
			 * the private runtime copy after the old erase succeeds.
			 * The unused tail of the new group needs no physical erase.
			 */
			ret = apple_sftl_account_release(readback, retiring,
							 APPLE_SFTL_RELEASED_CONTEXT);
			if (!ret)
				ret = apple_sftl_account_release(readback, blocks[1],
								 APPLE_SFTL_RELEASED_CONTEXT);
			if (ret)
				goto failed;
			ret = sftl_reload_plan(sftl, gc, &cold);
			if (ret)
				goto failed;
		}
		if (!sftl_retired_candidate(cold, block) || test_bit(landing, cold->unknown_lane_flags) ||
		    test_bit(landing, cold->reserved) || test_bit(landing, cold->vfl_reserved) ||
		    (cold->native_context && (cold->roles[landing] != SFTL_OPEN_DATA ||
					      cold->roles[block] != SFTL_DIRTY_FREE))) {
			ret = -EBADMSG;
			goto failed;
		}
		ret = sftl_erase_verified(sftl, block, deadline);
		if (ret)
			goto failed;
		if (sftl->native_context) {
			ret = apple_sftl_account_release(readback, block, APPLE_SFTL_ERASED_DONOR);
			if (!ret)
				ret = sftl->checkpoint_ops->finish_native(sftl->checkpoint_priv,
								readback, retiring, blocks[1], block);
			if (ret)
				goto failed;
		}
		sftl_adopt_checkpoint(sftl, cold);
		__set_bit(block, sftl->used);
		sftl->spare = block;
		goto out;
	}
	goto out;
failed:
	sftl->failed = true;
out:
	apple_sftl_free(cold);
	apple_sftl_snapshot_free(before);
	apple_sftl_checkpoint_free(readback);
	apple_sftl_checkpoint_free(image);
	apple_sftl_gc_free(gc);
	return ret;
}

static bool sftl_can_compact(struct apple_sftl *sftl)
{
	u32 block;

	if (!sftl->checkpoint_ops || !sftl->ppn->ops->erase_block ||
	    (!sftl->checkpoint_ops->prepare_native && !sftl->checkpoint_ops->install))
		return false;
	for (block = 1; block < sftl->geo->vfl_first; block++)
		if (sftl_closed_candidate(sftl, block) && test_bit(block, sftl->checkpoint_used))
			return true;
	return false;
}

static int sftl_claim_data_block(struct apple_sftl *sftl, bool compact, const u32 *fresh,
				 unsigned long deadline)
{
	u32 block, spare;
	int ret;

	if (sftl->spare != U32_MAX) {
		block = sftl->spare;
		sftl->spare = U32_MAX;
		ret = sftl_check_landing(sftl, block, deadline);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
	} else {
		if (!compact && sftl->geo->blank_dirty_first && sftl->native_context &&
		    sftl->ppn->ops->erase_block) {
			ret = sftl_reuse_blank_dirty(sftl, &block, deadline);
			if (ret == -ENOSPC && !sftl->failed)
				ret = sftl_take_blank(sftl, &block, deadline);
		} else {
			ret = sftl_take_blank(sftl, &block, deadline);
		}
		if (ret == -ENOSPC && !sftl->failed)
			ret = sftl_reclaim_retired(sftl, &block, deadline);
		if (ret)
			return ret;
	}
	/* Only reserve landing space when a complete commit backend exists. */
	if (!test_bit(block, sftl->unknown_lane_flags) && compact) {
		ret = sftl_take_blank(sftl, &spare, deadline);
		if (!ret)
			sftl->spare = spare;
		else if (ret == -ENOSPC && !sftl->failed) {
			/* Use already-retired space ahead of copying live records.
			 * Keep the checked landing available for a later transaction.
			 */
			ret = sftl_reclaim_retired(sftl, &spare, deadline);
			if (!ret) {
				sftl->spare = block;
				sftl_open_block(sftl, spare);
				return 0;
			}
			if (ret != -ENOSPC || sftl->failed) {
				if (!sftl->failed)
					sftl->spare = block;
				return ret;
			}
			ret = sftl_compact(sftl, block, deadline, fresh);
			if (!ret || sftl->failed)
				return ret;
			if (ret != -ENOSPC && ret != -EOPNOTSUPP) {
				sftl->spare = block;
				return ret;
			}
		} else {
			if (!sftl->failed)
				sftl->spare = block;
			return ret;
		}
	}
	sftl_open_block(sftl, block);
	return 0;
}

/*
 * One-site native saves (checkpoint_ops->prepare_save), as 12H321's cxtSave
 * (0x80dd10e0) leaves the media: the whole live map and the selected
 * generation's tables go into one verified blank site; the previous site
 * is erased once the new generation is complete and loads (0x80dd1864).
 * Then a single generation is on the media, every block its map no longer
 * references can be retired, and the erased previous site is held for the
 * next save. On a layout whose worst-case context needs two sites (13G36
 * on the P105) the base also names a second blank one, which the save
 * leaves unused and releases, as 13G36 does; the base page stays in the
 * first.
 */
static bool sftl_one_site(const struct apple_sftl *sftl)
{
	return sftl->checkpoint_ops && sftl->checkpoint_ops->prepare_save &&
	       sftl->native_context && sftl->ppn->ops->erase_block &&
	       !sftl->vfl_degraded && !sftl->context_degraded && sftl->context.count;
}

static u32 sftl_save_site(const struct apple_sftl *sftl)
{
	return sftl->context.items[0].address / sftl_stride(sftl);
}

/* A site this writer may program a whole save into: blank, owned by no map. */
static bool sftl_free_site(const struct apple_sftl *sftl, u32 block)
{
	return block && block < sftl->geo->vfl_first && sftl->lanes[block] &&
	       !sftl_block_protected(sftl, block) &&
	       !test_bit(block, sftl->unknown_lane_flags) &&
	       !test_bit(block, sftl->checkpoint_used) &&
	       !test_bit(block, sftl->trim_pinned) &&
	       !test_bit(block, sftl->abandoned) &&
	       !test_bit(block, sftl->torn) &&
	       !sftl_block_has_live_mapping(sftl, block);
}

/* Hold the site of the next save before data can take the last free block.
 * First a context site the selected table names but its base does not
 * (the one the previous save erased) or the site of a save cut short, then
 * any free block the writer could open.
 */
/* A blank context site that no base names, or the one a save left unused. */
static int sftl_hold_context_site(struct apple_sftl *sftl, u32 *out, unsigned long deadline)
{
	u32 named = sftl_save_site(sftl), block, i;
	bool blank;
	int ret;

	/* The site the selected save left unused first, as 13G36 would. */
	for (i = 0; i < sftl->geo->vfl_first; i++) {
		block = !i ? sftl->base_spare : i;
		if (block >= sftl->geo->vfl_first || (i && block == sftl->base_spare))
			continue;
		if (!block || block == named || block == sftl->site || block == sftl->site_spare ||
		    !sftl_free_site(sftl, block) ||
		    (sftl->roles[block] != SFTL_CONTEXT && !test_bit(block, sftl->torn_sites)) ||
		    !test_bit(block, sftl->reserved) || block == sftl->append_block)
			continue;
		ret = sftl_block_blank(sftl, block, deadline, &blank);
		if (ret)
			return ret;
		if (!blank)
			continue;
		__set_bit(block, sftl->used);
		*out = block;
		return 0;
	}
	return -ENOSPC;
}

/*
 * The second site of a layout whose saves name two (geo->spare_site): a
 * context site first, else a blank block. Without one a save names its
 * site alone, which 13G36's load takes alike.
 */
static int sftl_hold_spare(struct apple_sftl *sftl, unsigned long deadline)
{
	u32 block;
	int ret;

	if (sftl->site_spare != U32_MAX || !sftl->geo->spare_site)
		return 0;
	ret = sftl_hold_context_site(sftl, &block, deadline);
	if (ret == -ENOSPC && !sftl->failed)
		ret = sftl_take_blank(sftl, &block, deadline);
	if (ret == -ENOSPC && !sftl->failed)
		return 0;
	if (ret)
		return ret;
	sftl->site_spare = block;
	return 0;
}

static int sftl_hold_site(struct apple_sftl *sftl, unsigned long deadline)
{
	u32 block;
	int ret;

	if (sftl->site != U32_MAX)
		return sftl_hold_spare(sftl, deadline);
	ret = sftl_hold_context_site(sftl, &block, deadline);
	if (ret == -ENOSPC && !sftl->failed)
		ret = sftl_blank_reuse(sftl) ? sftl_reuse_blank_dirty(sftl, &block, deadline) :
					       -ENOSPC;
	if (ret == -ENOSPC && !sftl->failed)
		ret = sftl_take_blank(sftl, &block, deadline);
	if (ret)
		return ret;
	sftl->site = block;
	return sftl_hold_spare(sftl, deadline);
}

static int sftl_save_state(struct apple_sftl *sftl, struct apple_sftl_save_block *blocks,
			   unsigned long deadline)
{
	u32 block, slots;
	unsigned int chunk;
	int ret;

	for (block = 1; block < sftl->geo->subblocks; block++) {
		struct apple_sftl_save_block *b = &blocks[block];

		b->wear = sftl->wear[block];
		b->fixed = block >= sftl->geo->vfl_first || !sftl->lanes[block] ||
			   sftl_block_protected(sftl, block) ||
			   test_bit(block, sftl->unknown_lane_flags);
		if (b->fixed)
			continue;
		b->written = test_bit(block, sftl->written);
		b->erased = test_bit(block, sftl->erased);
		b->blank_head = test_bit(block, sftl->candidates) && !b->written;
		if (b->written) {
			b->closed = !test_bit(block, sftl->abandoned) &&
				    !test_bit(block, sftl->torn) && block != sftl->append_block;
			if (b->closed)
				b->summary = sftl_footer_chunks(sftl) << 1;
			continue;
		}
		/* A programmed block the selected table does not list as closed
		 * may have been closed after that save: 12H321's scan types it
		 * from its own pages, so take its summary flags from its last page.
		 */
		if (sftl->roles[block] == SFTL_CLOSED_DATA || b->blank_head)
			continue;
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		slots = sftl_slots(sftl, sftl->lanes[block]);
		ret = sftl_read_address(sftl, block * sftl_stride(sftl) + slots - sftl->lpp, &chunk);
		/* A last page that does not decode is no summary: 12H321's scan
		 * falls back to the block's open scan there (s_btoc_read
		 * 0x80dcf0f8), and the table entry carries no flags.
		 */
		if (ret == -EBADMSG) {
			dev_info(sftl->ppn->dev,
				 "save: block %u's last page does not read, saved without summary flags\n",
				 block);
			continue;
		}
		if (ret)
			return ret;
		if (sftl->oob[0] == 0x1c)
			b->summary = sftl->oob[1];
	}
	return 0;
}

/* What 12H321's own checks on the selected context found, for a build that
 * refused it: its valid-page statistic against the table's sum, the table's
 * largest entry, and the live map's extent.
 */
static void sftl_explain_build(struct apple_sftl *sftl, const struct apple_sftl_snapshot *snap)
{
	u32 block, sum = 0, most = 0, most_block = 0, over = 0, cursor = 0, gaps = 0, beyond = 0, i;
	struct apple_sftl_layout layout;
	const u8 *stats;

	if (!apple_sftl_records_layout(snap->opaque, snap->nr_opaque, &layout) ||
	    snap->nr_opaque < layout.opaque_records) {
		dev_warn(sftl->ppn->dev, "save check: context layout not recognised (%u records)\n",
			 snap->nr_opaque);
		return;
	}
	stats = snap->opaque[layout.stats_start].data;
	for (block = 0; block < layout.subblocks; block++) {
		const u8 *entry = snap->opaque[layout.sb_start + block / (APPLE_SFTL_CHUNK / 8)].data +
				  block % (APPLE_SFTL_CHUNK / 8) * 8;
		u32 valid = get_unaligned_le16(entry + 2);

		sum += valid;
		over += valid > layout.stride;
		if (valid > most) {
			most = valid;
			most_block = block;
		}
	}
	for (i = 0; i < snap->nr_runs; i++) {
		const struct apple_sftl_extent *run = &snap->runs[i];

		gaps += run->logical != cursor || !run->length;
		cursor = run->logical + run->length;
		if (run->provider != APPLE_SFTL_NO_ADDRESS &&
		    (run->provider >= layout.provider_limit ||
		     run->length > layout.provider_limit - run->provider))
			beyond++;
	}
	dev_warn(sftl->ppn->dev,
		 "save check: %u statistics, stat 9 %llu, table valid %u (largest %u, block %u; %u over %u), map %u runs to %u of %u (%u gaps, %u past the superblocks)\n",
		 get_unaligned_le32(stats), get_unaligned_le64(stats + 4 + 8 * 16 + 8), sum, most,
		 most_block, over, layout.stride, snap->nr_runs, cursor, layout.logical_pages, gaps,
		 beyond);
}

/*
 * Build a one-site save of the live map into the given site, under a base
 * that names it and the spare (U32_MAX for none), and complete its table
 * through the policy. Reads only: nothing is programmed. On a refusal
 * *stage names the step and the log line says why.
 */
static int sftl_save_image(struct apple_sftl *sftl, u32 old, u32 site, u32 spare,
			   unsigned long deadline, struct apple_sftl_snapshot **snap_out,
			   struct apple_sftl_checkpoint **image_out, const char **stage)
{
	struct apple_sftl_checkpoint *image = NULL;
	struct apple_sftl_save_block *blocks = NULL;
	struct apple_sftl_snapshot *snap = NULL;
	struct apple_sftl_save save;
	u32 refused = U32_MAX, names, old_spare = 0, sites[2] = { site, spare };
	u8 type = 0;
	int ret;

	*stage = "snapshot";
	ret = sftl_snapshot_locked(sftl, SFTL_GC_MAP_BYTES, &snap);
	if (ret)
		goto out;
	/*
	 * 12H321 names the one site it allocates (s_cxt_alloc_sbs, 0x80dd1990),
	 * 13G36 on the P105 two, with the base page in the first: the old site.
	 * The second may since hold iOS's data, or be the one this save takes.
	 */
	*stage = "base";
	names = get_unaligned_le32(snap->opaque[0].data);
	if (names == 2)
		old_spare = get_unaligned_le32(snap->opaque[0].data + 8);
	if (!names || names > 2 || get_unaligned_le32(snap->opaque[0].data + 4) != old ||
	    old == site || old == spare || site == spare ||
	    (names == 2 && (!old_spare || old_spare >= sftl->geo->subblocks ||
			    old_spare == old))) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	if (old_spare == site || old_spare == spare)
		old_spare = 0;
	*stage = "build";
	ret = apple_sftl_checkpoint_build(snap, sites, spare == U32_MAX ? 1 : 2,
					  sftl_slots(sftl, sftl->lanes[site]), &image);
	if (ret) {
		/* Once per cause: a refused save is retried at every claim. */
		if (ret == -EBADMSG && sftl->refused_err != -EBADMSG)
			sftl_explain_build(sftl, snap);
		goto out;
	}
	blocks = kvcalloc(sftl->geo->subblocks, sizeof(*blocks), GFP_KERNEL);
	if (!blocks) {
		ret = -ENOMEM;
		goto out;
	}
	*stage = "block state";
	ret = sftl_save_state(sftl, blocks, deadline);
	if (ret)
		goto out;
	save = (struct apple_sftl_save) {
		.blocks = blocks, .nr_blocks = sftl->geo->subblocks,
		.site = site, .old_site = old,
		.spare = spare == U32_MAX ? 0 : spare, .old_spare = old_spare,
		.refused_block = &refused, .refused_type = &type,
	};
	*stage = "policy";
	ret = sftl->checkpoint_ops->prepare_save(sftl->checkpoint_priv, image, &save);
	if (ret == -EBADMSG && refused != U32_MAX && sftl->refused_err != -EBADMSG)
		dev_warn(sftl->ppn->dev,
			 "save check: the policy cannot save block %u (type %u, %u valid, wear %u)\n",
			 refused, type, sftl->live_refs && sftl->live_refs_valid ?
			 sftl->live_refs[refused] : U32_MAX, sftl->wear[refused]);
out:
	kvfree(blocks);
	if (ret) {
		apple_sftl_checkpoint_free(image);
		apple_sftl_snapshot_free(snap);
		return ret;
	}
	*snap_out = snap;
	*image_out = image;
	return 0;
}

/* The cold load must take the new generation, and with it the same map. */
static int sftl_check_save(struct apple_sftl *sftl, struct apple_sftl *cold,
			   const struct apple_sftl_snapshot *expected,
			   const struct apple_sftl_checkpoint *image, u32 site)
{
	struct apple_sftl_snapshot found = {};
	bool same;

	if (!cold->native_context || cold->vfl_degraded || cold->context_degraded ||
	    cold->checkpoint_sequence != image->sequence ||
	    cold->sequence != image->sequence || cold->journal_sequence != image->sequence ||
	    !cold->context.count || sftl_save_site(cold) != site ||
	    cold->roles[site] != SFTL_CONTEXT ||
	    memcmp(cold->lanes, sftl->lanes, sizeof(sftl->lanes)))
		return -EBADMSG;
	found.runs = kvcalloc(cold->nr_runs, sizeof(*found.runs), GFP_KERNEL);
	if (!found.runs)
		return -ENOMEM;
	sftl_copy_map(cold, &found);
	same = apple_sftl_maps_equal(expected, &found);
	kvfree(found.runs);
	return same ? 0 : -EBADMSG;
}

/*
 * Load the media again and check that it selects the new save with the
 * same map. A targeted reload that disagrees is retried in full: only the
 * media, never the writer's own knowledge, can fail a save.
 */
static int sftl_verify_save(struct apple_sftl *sftl, const struct apple_sftl_snapshot *snap,
			    const struct apple_sftl_checkpoint *image, u32 site, u32 old,
			    struct apple_sftl **cold, bool *targeted, u32 *reads)
{
	u32 refresh[2] = { site, old };
	int ret;

	ret = sftl_reload(sftl, refresh, ARRAY_SIZE(refresh), cold, targeted);
	if (*cold)
		*reads += (*cold)->media_reads;
	if (!ret)
		ret = sftl_check_save(sftl, *cold, snap, image, site);
	if (!ret || !*targeted || ret == -ENOMEM)
		return ret;
	dev_warn(sftl->ppn->dev, "targeted check of checkpoint in block %u failed (%d), loading in full\n",
		 site, ret);
	apple_sftl_free(*cold);
	*cold = NULL;
	sftl->known = false;
	*targeted = false;
	ret = apple_sftl_load(sftl->ppn, cold);
	if (*cold)
		*reads += (*cold)->media_reads;
	return ret ?: sftl_check_save(sftl, *cold, snap, image, site);
}

static int sftl_publish(struct apple_sftl *sftl, unsigned long deadline)
{
	struct sftl_move move = { .sftl = sftl, .deadline = deadline };
	struct apple_sftl_checkpoint *image = NULL, *readback = NULL;
	struct apple_sftl_snapshot *snap = NULL;
	struct apple_sftl *cold = NULL;
	u32 old, site, spare, block, retired = 0, reads, stage_reads, erase_reads, check_reads = 0;
	ktime_t start = ktime_get(), staged, checked, erased;
	const char *stage = "site";
	bool targeted, targeted2;
	int ret;

	if (!sftl_one_site(sftl) || sftl->append_block != U32_MAX || sftl->evacuate ||
	    sftl->journal_sequence != sftl->sequence)
		return -EOPNOTSUPP;
	old = sftl_save_site(sftl);
	ret = sftl_hold_site(sftl, deadline);
	if (ret)
		goto refused;
	site = sftl->site;
	spare = sftl->site_spare;
	ret = sftl_save_image(sftl, old, site, spare, deadline, &snap, &image, &stage);
	if (ret)
		goto refused;
	/* From the first program on, only a load of the media knows the outcome. */
	reads = sftl->media_reads;
	stage = "stage";
	ret = apple_sftl_checkpoint_stage(image, site, sftl->lanes[site], &sftl_context_io,
					  &move, &readback);
	if (!ret && (readback->count != image->count ||
		     memcmp(readback->records, image->records,
			    array_size(image->count, sizeof(*image->records)))))
		ret = -EBADMSG;
	if (ret)
		goto failed;
	staged = ktime_get();
	stage_reads = sftl->media_reads - reads;
	sftl->site = U32_MAX;
	stage = "check";
	ret = sftl_verify_save(sftl, snap, image, site, old, &cold, &targeted, &check_reads);
	if (ret)
		goto failed;
	apple_sftl_free(cold);
	cold = NULL;
	checked = ktime_get();
	/* The new generation loads with the same map: retire the old site. */
	reads = sftl->media_reads;
	stage = "erase of the previous site";
	ret = sftl_erase_verified(sftl, old, deadline);
	if (ret)
		goto failed;
	erased = ktime_get();
	stage = "check after the erase";
	erase_reads = sftl->media_reads - reads;
	ret = sftl_verify_save(sftl, snap, image, site, old, &cold, &targeted2, &check_reads);
	if (ret)
		goto failed;
	/* Older context records elsewhere keep every block a fallback. */
	if (!cold->checkpoint_start)
		dev_warn(sftl->ppn->dev,
			 "checkpoint in block %u: older context records remain, nothing retires\n",
			 site);
	sftl_adopt_checkpoint(sftl, cold);
	bitmap_zero(sftl->written, SFTL_MAX_BLOCKS);
	bitmap_zero(sftl->erased, SFTL_MAX_BLOCKS);
	bitmap_zero(sftl->torn_sites, SFTL_MAX_BLOCKS);
	bitmap_zero(sftl->unverified, SFTL_MAX_BLOCKS);
	/* s_sb_erase_context: the erased previous site gains one wear. */
	sftl->wear[old]++;
	__set_bit(old, sftl->erased);
	sftl->site = old;
	__set_bit(old, sftl->used);
	/*
	 * The spare is released unused, as 13G36 releases the site its save
	 * did not fill (0x81093848): no erase, one more wear. It stays blank
	 * and named, and the next save names it again.
	 */
	if (spare != U32_MAX && sftl->wear[spare] < 0xfffe)
		sftl->wear[spare]++;
	/* What the save retired is free once reclaim has verified it. */
	for (block = 1; block < sftl->geo->vfl_first; block++) {
		if (block == old || block == site || block == spare ||
		    test_bit(block, sftl->abandoned) ||
		    test_bit(block, sftl->torn) || !sftl_retired_candidate(sftl, block))
			continue;
		__clear_bit(block, sftl->used);
		retired++;
	}
	sftl->saves++;
	sftl->refused_err = 0;
	if (spare != U32_MAX)
		dev_info(sftl->ppn->dev,
			 "checkpoint %llu in block %u (spare %u), previous site %u erased, %u blocks retired\n",
			 sftl->checkpoint_sequence, site, spare, old, retired);
	else
		dev_info(sftl->ppn->dev,
			 "checkpoint %llu in block %u, previous site %u erased, %u blocks retired\n",
			 sftl->checkpoint_sequence, site, old, retired);
	dev_info(sftl->ppn->dev,
		 "checkpoint %llu took %lld ms: stage %lld ms (%u pages, %u reads), %s check %lld ms, erase %lld ms (%u reads), %s check %lld ms; %u reads in the checks\n",
		 sftl->checkpoint_sequence, ktime_ms_delta(ktime_get(), start),
		 ktime_ms_delta(staged, start), DIV_ROUND_UP(image->count, sftl->lpp), stage_reads,
		 targeted ? "targeted" : "full", ktime_ms_delta(checked, staged),
		 ktime_ms_delta(erased, checked), erase_reads, targeted2 ? "targeted" : "full",
		 ktime_ms_delta(ktime_get(), erased), check_reads);
	ret = 0;
	goto out;
refused:
	/* Nothing was programmed: say which step refused, once per cause. */
	if (!sftl->failed && ret != sftl->refused_err)
		dev_warn(sftl->ppn->dev, "no checkpoint: %s refused (%d)\n", stage, ret);
	sftl->refused_err = sftl->failed ? 0 : ret;
	goto out;
failed:
	/* A partial or unverified save: no more writes this session. */
	dev_warn(sftl->ppn->dev, "checkpoint in block %u stopped at the %s (%d), writer stopped\n",
		 site, stage, ret);
	sftl->failed = true;
out:
	apple_sftl_free(cold);
	apple_sftl_checkpoint_free(readback);
	apple_sftl_checkpoint_free(image);
	apple_sftl_snapshot_free(snap);
	return ret;
}

/* Keep a site for the next save. When data runs out of blank blocks, save:
 * what the live map has stopped referencing becomes retired and reclaimable.
 */
static int sftl_claim_one_site(struct apple_sftl *sftl, unsigned long deadline)
{
	int ret;

	ret = sftl_hold_site(sftl, deadline);
	if (ret && (ret != -ENOSPC || sftl->failed))
		return ret;
	ret = sftl_claim_data_block(sftl, false, NULL, deadline);
	if (ret != -ENOSPC || sftl->failed || sftl->site == U32_MAX ||
	    sftl->sequence == sftl->checkpoint_sequence)
		return ret;
	ret = sftl_publish(sftl, deadline);
	if (ret && !sftl->failed) {
		/* Nothing was programmed: the media is as it was. */
		dev_warn(sftl->ppn->dev, "no checkpoint (%d): no space to reclaim\n", ret);
		return -ENOSPC;
	}
	if (ret)
		return ret;
	return sftl_claim_data_block(sftl, false, NULL, deadline);
}

static int sftl_claim_block(struct apple_sftl *sftl)
{
	unsigned long deadline = jiffies + SFTL_CLAIM_TIMEOUT;
	bool compact = sftl_can_compact(sftl);
	u32 fresh[2], count = ARRAY_SIZE(fresh), i;
	int ret;

	if (!compact && sftl_one_site(sftl))
		return sftl_claim_one_site(sftl, deadline);
	if (!compact || !sftl->native_context)
		return sftl_claim_data_block(sftl, compact, NULL, deadline);
	/* A healthy compacting writer needs space for both user data and a
	 * distinct new context group. Reserve in memory before choosing data
	 * space so a blank context site cannot also become the landing block.
	 */
	ret = sftl->checkpoint_ops->reserve(sftl->checkpoint_priv, fresh, &count);
	if (ret == -ENOSPC || ret == -EOPNOTSUPP)
		return sftl_claim_data_block(sftl, false, NULL, deadline);
	if (ret)
		return ret;
	if (count != ARRAY_SIZE(fresh) || fresh[0] == fresh[1])
		return -EBADMSG;
	for (i = 0; i < count; i++) {
		u32 b = fresh[i];

		if (!b || b >= sftl->geo->vfl_first || !sftl->lanes[b] ||
		    sftl->roles[b] != SFTL_CLEAN_FREE || !test_bit(b, sftl->candidates) ||
		    test_bit(b, sftl->used) || test_bit(b, sftl->checkpoint_used) ||
		    test_bit(b, sftl->trim_pinned) ||
		    sftl_block_has_live_mapping(sftl, b) ||
		    test_bit(b, sftl->reserved) || sftl_block_protected(sftl, b) ||
		    test_bit(b, sftl->unknown_lane_flags) || test_bit(b, sftl->fallback_occupied))
			return -EBADMSG;
	}
	for (i = 0; i < count; i++)
		__set_bit(fresh[i], sftl->used);
	ret = sftl_claim_data_block(sftl, true, fresh, deadline);
	for (i = 0; i < count; i++) {
		if (test_bit(fresh[i], sftl->reserved))
			continue;
		__clear_bit(fresh[i], sftl->used);
		sftl->next_candidate = min(sftl->next_candidate, fresh[i]);
	}
	if (ret == -ENOSPC && !sftl->failed)
		return sftl_claim_data_block(sftl, false, NULL, deadline);
	return ret;
}

void apple_sftl_set_checkpoint_ops(struct apple_sftl *sftl,
				   const struct apple_sftl_checkpoint_ops *ops, void *priv)
{
	mutex_lock(&sftl->lock);
	sftl->checkpoint_ops = NULL;
	if (ops) {
		bool mixed = ops->prepare_native || ops->read_native_stats || ops->finish_native;

		if (sftl->native_context && !ops->install) {
			if ((ops->prepare_native && ops->read_native_stats && ops->finish_native && ops->reserve) ||
			    (ops->account_retired && !mixed && !ops->reserve))
				sftl->checkpoint_ops = ops;
		} else if (!sftl->native_context && !mixed && !ops->account_retired && ops->reserve && ops->install) {
			sftl->checkpoint_ops = ops;
		}
	}
	sftl->checkpoint_priv = priv;
	mutex_unlock(&sftl->lock);
}
EXPORT_SYMBOL_GPL(apple_sftl_set_checkpoint_ops);

const struct apple_sftl_checkpoint_ops *apple_sftl_layout_checkpoint_ops(struct apple_sftl *sftl)
{
	return sftl ? sftl->geo->checkpoint : NULL;
}
EXPORT_SYMBOL_GPL(apple_sftl_layout_checkpoint_ops);

static int sftl_give_up(struct apple_sftl *sftl, u32 address, const u8 *data,
			const u8 *oob, int err);

static int sftl_close_block(struct apple_sftl *sftl)
{
	u64 span = sftl->sequence - sftl->append_base + 1;
	u8 meta[SFTL_META];
	unsigned int chunk, index;
	int ret;

	if (!span || span > U32_MAX)
		return -EOVERFLOW;
	put_unaligned_le64(sftl->append_base << 16 |
			   (u64)(sftl_footer_chunks(sftl) << 1) << 8 | 0x1c, meta);
	put_unaligned_le32(span, meta + 8);
	put_unaligned_le16(sftl_footer_chunks(sftl), meta + 12);
	put_unaligned_le16(0xffff, meta + 14);
	for (chunk = 0; chunk < sftl->lpp; chunk++)
		memcpy(sftl->stage_oob + chunk * SFTL_META, meta, SFTL_META);
	for (index = 0; index < sftl_footer_chunks(sftl) / sftl->lpp; index++) {
		u32 address = sftl->append_block * sftl_stride(sftl) +
			      sftl->append_capacity + index * sftl->lpp;
		const u8 *data = sftl->footer + index * sftl->psize;

		ret = sftl_program_address(sftl, address, data, sftl->stage_oob);
		/* A summary consumes no sequence. A given-up block moves its data. */
		if (ret)
			return sftl_give_up(sftl, address, data, sftl->stage_oob, ret) == SFTL_RETRY ?
			       0 : -EIO;
	}
	ret = sftl_remember_user_seq(sftl, sftl->append_block, sftl->footer, sftl->footer_runs);
	if (ret)
		return ret;
	sftl->append_block = U32_MAX;
	return 0;
}

/*
 * Program failures (Cascadia's specification, section 4.9): program nothing
 * more into the block in this session and do not close it. Every live page
 * the map places there moves to the append point with a new sequence,
 * keeping its type and, for relocated user data, its user epoch, as
 * reclamation does. The VFL is never touched; a really bad block meets its
 * next failure under iOS, which retires it.
 *
 * A failed page that reads back erased consumed nothing, so its sequences
 * are offered again. One that reads back exactly as programmed holds valid
 * records, and a torn one is skipped by a fresh load; their sequences stay
 * used. A torn summary page stops the writer.
 */
static int sftl_give_up(struct apple_sftl *sftl, u32 address, const u8 *data,
			const u8 *oob, int err)
{
	u32 block = sftl->append_block;
	unsigned int chunk;
	bool blank, landed, trim_landed;
	int ret;

	if (err == -EINVAL || err == -ERANGE || ++sftl->failures > SFTL_FAIL_MAX)
		goto stop;
	ret = sftl_read_address(sftl, address, &chunk);
	blank = !ret && sftl_erased(sftl->oob, sftl->osize) &&
		sftl_erased(sftl->page, sftl->psize);
	landed = !ret && !memcmp(sftl->oob, oob, sftl->osize) &&
		 !memcmp(sftl->page, data, sftl->psize);
	trim_landed = landed && get_unaligned_le32(oob + 8) == SFTL_TRIM;
	if (trim_landed) {
		__set_bit(block, sftl->trim_pinned);
		ret = sftl_apply_trim(sftl, data);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
	}
	/* A torn summary is not recognised at load. */
	if (!blank && !landed && oob[0] == 0x1c)
		goto stop;
	/* A torn data page is the block's last programmed page: a fresh load
	 * skips it and accounts its lpp sequences, which are not reused.
	 */
	if (!blank && oob[0] != 0x1c) {
		sftl->sequence += sftl->lpp;
		sftl->journal_sequence = sftl->sequence;
	}
	dev_warn(sftl->ppn->dev, "program at %#x failed (%d): block %u given up\n",
		 address, err, block);
	__set_bit(block, sftl->abandoned);
	sftl->append_block = U32_MAX;
	sftl->evacuate = true;
	/* Exact readback proves a TRIM committed despite the provider error.
	 * Its live effect now matches cold replay, so another copy is unnecessary.
	 */
	return trim_landed ? 0 : SFTL_RETRY;
stop:
	sftl->failed = true;
	return err;
}

/* Stamp a page for the append point. A relocated type-1 user page keeps
 * the user epoch it was first written with; every other record carries the
 * epoch of its new sequence.
 */
static void sftl_stamp_page(struct apple_sftl *sftl, u8 *oob, bool relocated)
{
	unsigned int chunk;

	for (chunk = 0; chunk < sftl->lpp; chunk++) {
		u8 *meta = oob + chunk * SFTL_META;
		u64 sequence = sftl->sequence + 1 + chunk;
		bool keep = relocated && meta[0] == 1 && !meta[1] &&
			    get_unaligned_le32(meta + 8) < sftl->geo->lpages;

		put_unaligned_le64(sequence << 16 | get_unaligned_le16(meta), meta);
		if (!keep)
			put_unaligned_le32(sequence >> 16, meta + 12);
	}
}

/*
 * Program one page at the append point and publish it. SFTL_RETRY means the
 * block was given up and the page must be offered again after evacuation.
 */
static int sftl_append_once(struct apple_sftl *sftl, const u8 *page, u8 *oob, bool relocated)
{
	unsigned int chunk;
	u32 address;
	bool trim;
	int ret;

	if (sftl->append_block == U32_MAX) {
		ret = sftl_claim_block(sftl);
		if (ret)
			return ret;
	}
	if (sftl->sequence > SFTL_SEQUENCE - sftl->lpp)
		return -EOVERFLOW;
	sftl_stamp_page(sftl, oob, relocated);
	address = sftl->append_block * sftl_stride(sftl) + sftl->append_position;
	trim = get_unaligned_le32(oob + 8) == SFTL_TRIM;
	ret = sftl_program_address(sftl, address, page, oob);
	if (ret)
		return sftl_give_up(sftl, address, page, oob, ret);
	/* A discard becomes visible only after the whole physical program unit
	 * reads back byte-for-byte. A mismatch follows normal give-up recovery;
	 * cold replay then sees either a complete trim or a torn final page.
	 */
	if (trim) {
		ret = sftl_read_address(sftl, address, &chunk);
		if (ret || memcmp(sftl->page, page, sftl->psize) ||
		    memcmp(sftl->oob, oob, sftl->osize))
			return sftl_give_up(sftl, address, page, oob, ret ?: -EBADMSG);
		__set_bit(sftl->append_block, sftl->trim_pinned);
		ret = sftl_apply_trim(sftl, page);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
	}
	for (chunk = 0; chunk < sftl->lpp; chunk++) {
		u32 key = get_unaligned_le32(oob + chunk * SFTL_META + 8);

		/* Padding advances the journal and closes the BTOC without
		 * changing a logical mapping.
		 */
		if (key == SFTL_PAD || key == SFTL_TRIM)
			ret = 0;
		else
			ret = sftl_replace(sftl, key, 1, address + chunk);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
		sftl_append_summary(sftl, oob + chunk * SFTL_META);
	}
	sftl->sequence += sftl->lpp;
	sftl->journal_sequence = sftl->sequence;
	sftl->append_position += sftl->lpp;
	if (sftl->append_position == sftl->append_capacity) {
		ret = sftl_close_block(sftl);
		if (ret)
			sftl->failed = true;
	}
	return ret;
}

/* Logical pages the map still places in the given blocks, in logical order. */
static int sftl_collect_live(struct apple_sftl *sftl, const unsigned long *set,
			     u32 **out, u32 *count)
{
	u32 stride = sftl_stride(sftl), n = 0, pass, *keys = NULL;
	struct rb_node *node;

	for (pass = 0; pass < 2; pass++) {
		for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
			const struct sftl_run *run = rb_entry(node, struct sftl_run, node);
			u32 first, last, block;

			if (run->provider == SFTL_UNMAPPED)
				continue;
			first = run->provider;
			last = run->provider + run->end - run->start - 1;
			for (block = first / stride; block <= last / stride; block++) {
				u32 from = max(first, block * stride);
				u32 to = min(last, block * stride + stride - 1), a;

				if (!test_bit(block, set))
					continue;
				for (a = from; a <= to; a++) {
					if (keys)
						keys[n] = run->start + a - first;
					n++;
				}
			}
		}
		if (pass || !n)
			break;
		keys = kvmalloc_array(n, sizeof(*keys), GFP_NOIO);
		if (!keys)
			return -ENOMEM;
		n = 0;
	}
	*out = keys;
	*count = n;
	return 0;
}

/* Read up to lpp live pages for relocation; a short tail repeats the last. */
static int sftl_load_move(struct apple_sftl *sftl, const u32 *keys, u32 count, u32 first)
{
	unsigned int c, chunk;
	int ret;

	for (c = 0; c < sftl->lpp; c++) {
		u32 key = keys[min(first + c, count - 1)];
		const struct sftl_run *run = sftl_find(sftl, key);
		const u8 *meta;

		if (!run || run->provider == SFTL_UNMAPPED)
			return -EBADMSG;
		ret = sftl_read_address(sftl, run->provider + key - run->start, &chunk);
		if (ret)
			return ret;
		meta = sftl->oob + chunk * SFTL_META;
		if ((meta[0] != 1 && meta[0] != 2) || get_unaligned_le32(meta + 8) != key)
			return -EBADMSG;
		memcpy(sftl->move + c * SFTL_CHUNK, sftl->page + chunk * SFTL_CHUNK, SFTL_CHUNK);
		memcpy(sftl->move_oob + c * SFTL_META, meta, SFTL_META);
	}
	return 0;
}

/* Move everything out of the given-up blocks. Another failure gives up the
 * new block as well and starts over from the map.
 */
static int sftl_evacuate(struct apple_sftl *sftl)
{
	u32 *keys = NULL, count = 0, i;
	int ret = 0;

	while (sftl->evacuate && !ret) {
		sftl->evacuate = false;
		kvfree(keys);
		ret = sftl_collect_live(sftl, sftl->abandoned, &keys, &count);
		for (i = 0; !ret && i < count && !sftl->evacuate; i += sftl->lpp) {
			ret = sftl_load_move(sftl, keys, count, i);
			if (ret) {
				sftl->failed = true;
				break;
			}
			ret = sftl_append_once(sftl, sftl->move, sftl->move_oob, true);
			if (ret == SFTL_RETRY)
				ret = 0;
		}
	}
	/* Leave unfinished work for the next request unless the writer stopped. */
	if (ret && !sftl->failed)
		sftl->evacuate = true;
	kvfree(keys);
	return ret;
}

/*
 * Compaction on one-site layouts, as 12H321's foreground GC does it.
 *
 * 12H321 runs s_gc_make_write_space (0x80dd381c) before every host write:
 * while free capacity is below the request plus (C + 6) superblocks, where
 * C = 1 is the context, s_gc_step (0x80dd2ed0) takes the closed data block
 * with the fewest valid pages for its usable capacity (ties to lower wear),
 * copies the pages its map still places there to the stream with a new
 * sequence, keeping each page's LBA and user sequence word, and then holds
 * the victim with no valid page; it is erased only when it is allocated
 * again. No journal record marks a move: the copies' higher sequences win
 * on replay.
 *
 * Here the held save site stands for C; geo->gc_reserve is the six. When a
 * block boundary finds no more than that many blocks free, a save first
 * retires what the map has already left behind. If that is not enough,
 * the next block opens as a landing and the victims whose live pages fit
 * move into it, through the same path that moves a given-up block's pages.
 * A victim comes back at the next save, which the next boundary short of
 * space publishes, and its reclaim erases it. A power cut anywhere leaves
 * either copy readable: the moved pages replay over the originals, and the
 * victim is erased only after a save that no longer references it loads.
 */

/* Blocks a claim could take now, besides the held save site and spare. */
static u32 sftl_free_blocks(struct apple_sftl *sftl)
{
	bool reuse = sftl_blank_reuse(sftl);
	u32 block, n = 0;

	for (block = 1; block < sftl->geo->vfl_first; block++) {
		if (test_bit(block, sftl->used) || block == sftl->site || block == sftl->site_spare)
			continue;
		if (sftl_blank_site(sftl, block) ||
		    (reuse && test_bit(block, sftl->candidates) && sftl_dirty_free_site(sftl, block)) ||
		    (!sftl_block_has_live_mapping(sftl, block) && sftl_retired_candidate(sftl, block) &&
		     !test_bit(block, sftl->unverified) && sftl->wear[block] != 0xffff))
			n++;
	}
	return n;
}

/* A closed data block the next save would retire, with no live page left. */
static bool sftl_gc_closed(struct apple_sftl *sftl, u32 block)
{
	/* checkpoint_used only says the saved map still points here: the next
	 * save, after the move, no longer does.
	 */
	if (!sftl->lanes[block] || block == sftl->append_block || block == sftl->site ||
	    block == sftl->site_spare ||
	    block == sftl_save_site(sftl) || test_bit(block, sftl->reserved) ||
	    sftl_block_protected(sftl, block) || test_bit(block, sftl->unknown_lane_flags) ||
	    test_bit(block, sftl->trim_pinned) ||
	    test_bit(block, sftl->abandoned) || test_bit(block, sftl->torn) ||
	    test_bit(block, sftl->torn_sites) || test_bit(block, sftl->unverified))
		return false;
	/* Closed by this writer since the save, or closed in the saved table. */
	return test_bit(block, sftl->written) ||
	       (sftl->roles[block] == SFTL_CLOSED_DATA && test_bit(block, sftl->old_closed));
}

static u32 sftl_pending_blocks(struct apple_sftl *sftl)
{
	u32 block, n = 0;

	for (block = 1; block < sftl->geo->vfl_first; block++)
		if (!sftl_block_has_live_mapping(sftl, block) && sftl_gc_closed(sftl, block))
			n++;
	return n;
}

/*
 * The victim s_gc_step would take: fewest live pages for its usable
 * capacity, ties to lower wear, then to the lower index. It must gain
 * space, and its pages, a page at a time, must fit the landing with a page
 * left for the request that is waiting.
 */
static u32 sftl_gc_victim(struct apple_sftl *sftl, u32 room)
{
	u32 block, best = U32_MAX;
	u64 best_score = U64_MAX;

	for (block = 1; block < sftl->geo->vfl_first; block++) {
		u32 live = sftl->live_refs[block], slots = sftl_slots(sftl, sftl->lanes[block]);
		u64 score;

		if (!live || test_bit(block, sftl->gc) || !sftl_gc_closed(sftl, block) ||
		    live >= slots - sftl_footer_chunks(sftl) ||
		    round_up(live, sftl->lpp) + sftl->lpp > room)
			continue;
		score = div_u64((u64)live * sftl_stride(sftl), slots);
		if (score < best_score ||
		    (score == best_score && sftl->wear[block] < sftl->wear[best])) {
			best = block;
			best_score = score;
		}
	}
	return best;
}

/* The checks the victim's reclaim will make, before any page moves. */
static int sftl_gc_verify(struct apple_sftl *sftl, u32 block, unsigned long deadline)
{
	struct apple_sftl_gc_block victim = {
		.block = block, .lanes = sftl->lanes[block], .closed = true,
	};
	u8 *footer;
	int ret;

	/* Closed since the save: the writer's own summary, checked at reclaim. */
	if (test_bit(block, sftl->written))
		return 0;
	/* sftl_verify_closed reads the summary into the open block's buffer. */
	footer = kvmalloc(SFTL_FOOTER_BYTES, GFP_NOIO);
	if (!footer)
		return -ENOMEM;
	memcpy(footer, sftl->footer, SFTL_FOOTER_BYTES);
	ret = sftl_verify_closed(sftl, &victim, deadline, false);
	memcpy(sftl->footer, footer, SFTL_FOOTER_BYTES);
	kvfree(footer);
	return ret;
}

/* Move every page the map places in the victim to the open block. */
static int sftl_gc_move(struct apple_sftl *sftl, u32 block)
{
	u32 *keys = NULL, count = 0, i;
	int ret;

	__set_bit(block, sftl->gc);
again:
	kvfree(keys);
	keys = NULL;
	ret = sftl_collect_live(sftl, sftl->gc, &keys, &count);
	for (i = 0; !ret && i < count; i += sftl->lpp) {
		ret = sftl_load_move(sftl, keys, count, i);
		if (ret) {
			/* Nothing changed for these pages: leave the block alone. */
			__set_bit(block, sftl->unverified);
			break;
		}
		ret = sftl_append_once(sftl, sftl->move, sftl->move_oob, true);
		if (ret == SFTL_RETRY) {
			ret = sftl_evacuate(sftl);
			if (!ret && !sftl->failed)
				goto again;
		}
	}
	kvfree(keys);
	__clear_bit(block, sftl->gc);
	return ret;
}

static int sftl_collect(struct apple_sftl *sftl)
{
	unsigned long deadline = jiffies + SFTL_CLAIM_TIMEOUT;
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 landing, victims = 0;
	int ret = 0;

	if (!sftl->geo->gc_reserve || !sftl_one_site(sftl) || sftl->collecting ||
	    sftl->evacuate || sftl->failed || sftl->append_block != U32_MAX ||
	    !sftl->live_refs || !sftl->live_refs_valid ||
	    sftl_free_blocks(sftl) > sftl->geo->gc_reserve)
		return 0;
	sftl->collecting = true;
	/* The staged request's metadata: a block closed meanwhile reuses it. */
	memcpy(oob, sftl->stage_oob, sizeof(oob));
	/* Retire what the map already left behind before copying anything. */
	if (sftl_pending_blocks(sftl) && sftl->sequence != sftl->checkpoint_sequence) {
		ret = sftl_publish(sftl, deadline);
		/* A refused save leaves nothing to gain from moving pages. */
		if (ret || sftl_free_blocks(sftl) > sftl->geo->gc_reserve)
			goto out;
	}
	if (!sftl_free_blocks(sftl))
		goto out;
	ret = sftl_claim_block(sftl);
	if (ret)
		goto out;
	landing = sftl->append_block;
	while (victims < SFTL_GC_VICTIMS && sftl->append_block == landing && !sftl->failed) {
		u32 block = sftl_gc_victim(sftl, sftl->append_capacity - sftl->append_position);
		u32 live;

		if (block == U32_MAX)
			break;
		ret = sftl_gc_verify(sftl, block, deadline);
		if (ret == -EBADMSG || ret == -EOPNOTSUPP) {
			/* Its reclaim would refuse it: copying would gain nothing. */
			__set_bit(block, sftl->unverified);
			ret = 0;
			continue;
		}
		if (ret)
			break;
		live = sftl->live_refs[block];
		ret = sftl_gc_move(sftl, block);
		if (ret)
			break;
		victims++;
		sftl->gc_victims++;
		sftl->gc_moved += live;
		dev_info(sftl->ppn->dev, "compacted block %u (%u live pages, wear %u) into block %u\n",
			 block, live, sftl->wear[block], landing);
	}
out:
	memcpy(sftl->stage_oob, oob, sizeof(oob));
	sftl->collecting = false;
	/* Only a stopped writer fails the request; otherwise it claims as before. */
	return sftl->failed ? (ret ?: -EIO) : 0;
}

/*
 * A page the package wants rewritten (42) still reads good. Where the
 * writer compacts, the live pages of one closed data block with such a
 * page move to the open block before a request, as compaction moves a
 * victim's, while the disk has room for them; the next save retires the
 * block and its reclaim erases it. A context, open or VFL block is left as
 * it is: the next save rewrites the context, iOS the rest. A move that
 * fails leaves the block as it was and does not fail the request.
 */
static int sftl_refresh_move(struct apple_sftl *sftl)
{
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 block, live;
	int ret = 0;

	if (!sftl->geo->gc_reserve || !sftl_one_site(sftl) || sftl->collecting ||
	    sftl->evacuate || sftl->failed || !sftl->live_refs || !sftl->live_refs_valid)
		return 0;
	for_each_set_bit(block, sftl->refresh_due, sftl->geo->subblocks) {
		if (!sftl_block_has_live_mapping(sftl, block)) {
			__clear_bit(block, sftl->refresh_due);
			continue;
		}
		if (block != sftl->append_block && !test_bit(block, sftl->gc) &&
		    sftl_gc_closed(sftl, block))
			break;
	}
	if (block >= sftl->geo->subblocks ||
	    sftl_free_blocks(sftl) <= sftl->geo->gc_reserve)
		return 0;
	sftl->collecting = true;
	/* The staged request's metadata: a block closed meanwhile reuses it. */
	memcpy(oob, sftl->stage_oob, sizeof(oob));
	live = sftl->live_refs[block];
	ret = sftl_gc_move(sftl, block);
	__clear_bit(block, sftl->refresh_due);
	if (!ret) {
		sftl->refresh_moved++;
		dev_info(sftl->ppn->dev, "refreshed block %u: %u live pages moved\n",
			 block, live);
	} else if (!sftl->failed) {
		dev_warn(sftl->ppn->dev, "refresh of block %u failed (%d); left as it is\n",
			 block, ret);
		ret = 0;
	}
	memcpy(sftl->stage_oob, oob, sizeof(oob));
	sftl->collecting = false;
	return ret;
}

static int sftl_append(struct apple_sftl *sftl, const u8 *page, u8 *oob, bool relocated)
{
	int ret;

	do {
		ret = sftl_evacuate(sftl);
		if (!ret)
			ret = sftl_refresh_move(sftl);
		if (!ret)
			ret = sftl_collect(sftl);
		if (!ret)
			ret = sftl_append_once(sftl, page, oob, relocated);
	} while (ret == SFTL_RETRY);
	if (!ret)
		ret = sftl_evacuate(sftl);
	return ret;
}

int apple_sftl_write(struct apple_sftl *sftl, u32 logical_page,
		     const u8 *data, unsigned int count)
{
	unsigned int chunk;
	int ret;

	if (!sftl || !data || !count || count > sftl->lpp ||
	    logical_page >= sftl->geo->disk_pages ||
	    count > sftl->geo->disk_pages - logical_page)
		return -EINVAL;
	if ((sftl->lpp != 4 && sftl->lpp != 2) || !sftl->geo->writer)
		return -EROFS;
	mutex_lock(&sftl->lock);
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	if (sftl->sequence > SFTL_SEQUENCE - sftl->lpp) {
		ret = -EOVERFLOW;
		goto out;
	}
	ret = sftl_writer_prepare(sftl);
	if (ret)
		goto out;
	for (chunk = 0; chunk < sftl->lpp; chunk++) {
		unsigned int index = min(chunk, count - 1);

		memcpy(sftl->stage + chunk * SFTL_CHUNK, data + index * SFTL_CHUNK, SFTL_CHUNK);
		sftl_data_meta(sftl->stage_oob + chunk * SFTL_META, 0, logical_page + index);
	}
	ret = sftl_append(sftl, sftl->stage, sftl->stage_oob, false);
out:
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_write);

int apple_sftl_trim(struct apple_sftl *sftl, u32 logical_page, unsigned int count)
{
	struct sftl_run *run;
	unsigned int chunk;
	int ret;

	if (!sftl || !count || logical_page >= sftl->geo->disk_pages ||
	    count > sftl->geo->disk_pages - logical_page)
		return -EINVAL;
	if ((sftl->lpp != 4 && sftl->lpp != 2) || !sftl->geo->writer)
		return -EROFS;
	mutex_lock(&sftl->lock);
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	if (sftl->sequence > SFTL_SEQUENCE - sftl->lpp) {
		ret = -EOVERFLOW;
		goto out;
	}
	run = sftl_find(sftl, logical_page);
	if (run && run->provider == SFTL_UNMAPPED && count <= run->end - logical_page) {
		ret = 0;
		goto out;
	}
	ret = sftl_writer_prepare(sftl);
	if (ret)
		goto out;
	/* Native TRIM payload: count followed by (start, length) in 4 KiB
	 * logical pages. Only the first chunk is the type-2 record; the rest of
	 * the physical program unit are ordinary PAD records.
	 */
	memset(sftl->stage, 0, sftl->psize);
	put_unaligned_le32(1, sftl->stage);
	put_unaligned_le32(logical_page, sftl->stage + 4);
	put_unaligned_le32(count, sftl->stage + 8);
	for (chunk = 0; chunk < sftl->lpp; chunk++)
		sftl_data_meta(sftl->stage_oob + chunk * SFTL_META, 0,
			       chunk ? SFTL_PAD : SFTL_TRIM);
	sftl->stage_oob[0] = 2;
	ret = sftl_append(sftl, sftl->stage, sftl->stage_oob, false);
out:
	mutex_unlock(&sftl->lock);
	return ret;
}

/*
 * Finish an open data block with native padding records and publish its BTOC.
 * Each program and the closing footer complete synchronously. Ordinary flush
 * keeps its existing meaning and leaves an open block available for appends.
 */
int apple_sftl_seal(struct apple_sftl *sftl)
{
	unsigned int chunk;
	bool save;
	int ret = 0;

	if (!sftl)
		return -EINVAL;
	if ((sftl->lpp != 4 && sftl->lpp != 2) || !sftl->geo->writer)
		return -EROFS;
	mutex_lock(&sftl->lock);
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	/* A one-site layout also saves what the writer wrote since its last save. */
	save = sftl_one_site(sftl) && !bitmap_empty(sftl->written, SFTL_MAX_BLOCKS);
	if (sftl->append_block == U32_MAX && !sftl->evacuate && !save)
		goto out;
	ret = sftl_writer_prepare(sftl);
	if (ret)
		goto out;
	if (sftl->evacuate) {
		ret = sftl_evacuate(sftl);
		if (ret || sftl->failed)
			goto out;
	}
	if (sftl->append_block != U32_MAX) {
		memset(sftl->stage, 0xff, sftl->psize);
		for (chunk = 0; chunk < sftl->lpp; chunk++)
			sftl_data_meta(sftl->stage_oob + chunk * SFTL_META, 0, SFTL_PAD);
		while (!ret && sftl->append_block != U32_MAX)
			ret = sftl_append(sftl, sftl->stage, sftl->stage_oob, false);
	}
	/* The next boot, Linux or iOS, then starts at this save, no replay. */
	if (!ret && save && sftl->sequence != sftl->checkpoint_sequence) {
		ret = sftl_publish(sftl, jiffies + SFTL_CLAIM_TIMEOUT);
		/* Nothing was programmed: the journal still holds every write. */
		if (ret && !sftl->failed) {
			dev_warn(sftl->ppn->dev, "no checkpoint at seal (%d): the journal stays\n",
				 ret);
			ret = 0;
		}
	}
out:
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_seal);

/* A site for a save built only to be checked: the held one, or the first
 * sftl_hold_site would try, unprobed and unchanged; never other.
 */
static u32 sftl_probe_site(struct apple_sftl *sftl, u32 held, u32 other)
{
	u32 named = sftl_save_site(sftl), block, i;

	if (held != U32_MAX)
		return held;
	for (i = 0; i < sftl->geo->vfl_first; i++) {
		block = !i ? sftl->base_spare : i;
		if (block >= sftl->geo->vfl_first || (i && block == sftl->base_spare))
			continue;
		if (!block || block == named || block == other || block == sftl->append_block ||
		    !sftl_free_site(sftl, block))
			continue;
		if (sftl->roles[block] == SFTL_CONTEXT && test_bit(block, sftl->reserved))
			return block;
		if (!i)
			continue;
		if (test_bit(block, sftl->candidates) && !test_bit(block, sftl->used) &&
		    (sftl_blank_site(sftl, block) ||
		     (sftl_blank_reuse(sftl) && sftl_dirty_free_site(sftl, block))))
			return block;
	}
	return U32_MAX;
}

/*
 * Build the next one-site save as sftl_publish would, from the live map
 * and the selected generation, and complete it through the policy, but
 * program nothing. A refusal here is the refusal every save would meet;
 * the log names the step and the numbers that failed.
 */
int apple_sftl_check_save(struct apple_sftl *sftl)
{
	struct apple_sftl_checkpoint *image = NULL;
	struct apple_sftl_snapshot *snap = NULL;
	const char *stage = "site";
	u32 site, spare = U32_MAX;
	int ret;

	if (!sftl)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	if (!sftl_one_site(sftl) || sftl->failed) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	site = sftl_probe_site(sftl, sftl->site, sftl->site_spare);
	if (sftl->geo->spare_site && site != U32_MAX)
		spare = sftl_probe_site(sftl, sftl->site_spare, site);
	ret = site == U32_MAX ? -ENOSPC :
	      sftl_save_image(sftl, sftl_save_site(sftl), site, spare,
			      jiffies + SFTL_CLAIM_TIMEOUT, &snap, &image, &stage);
	if (ret) {
		dev_warn(sftl->ppn->dev, "save check: %s refused (%d): no save can be published\n",
			 stage, ret);
	} else {
		struct apple_sftl_layout layout;
		u64 saved = 0, live = 0;
		u32 block, sum = 0;

		/* The loaded context's cached stat 9 and table sum, and the live
		 * total the save carries instead.
		 */
		if (apple_sftl_records_layout(snap->opaque, snap->nr_opaque, &layout) &&
		    snap->nr_opaque >= layout.opaque_records) {
			saved = get_unaligned_le64(snap->opaque[layout.stats_start].data +
						   4 + 8 * 16 + 8);
			for (block = 0; block < layout.subblocks; block++)
				sum += get_unaligned_le16(snap->opaque[layout.sb_start + block /
							  (APPLE_SFTL_CHUNK / 8)].data +
							  block % (APPLE_SFTL_CHUNK / 8) * 8 + 2);
		}
		apple_sftl_account_stat(image, 9, &live);
		if (spare != U32_MAX)
			dev_info(sftl->ppn->dev,
				 "save check: %u records into block %u (spare %u), accepted (stat 9 %llu, table valid %u, live %llu)\n",
				 image->count, site, spare, saved, sum, live);
		else
			dev_info(sftl->ppn->dev,
				 "save check: %u records into block %u, accepted (stat 9 %llu, table valid %u, live %llu)\n",
				 image->count, site, saved, sum, live);
	}
	apple_sftl_checkpoint_free(image);
	apple_sftl_snapshot_free(snap);
out:
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_check_save);

int apple_sftl_flush(struct apple_sftl *sftl)
{
	int ret;

	if (!sftl)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	/* Each program is complete and verified before apple_sftl_write returns. */
	ret = sftl->failed ? -EIO : 0;
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_flush);

void apple_sftl_get_info(struct apple_sftl *sftl, struct apple_sftl_info *info)
{
	u32 block;

	info->read_only = sftl->vfl_degraded || sftl->context_degraded || !sftl->geo->writer;
	info->fenced_write = sftl->geo->fenced_write;
	info->lpp = sftl->lpp;
	info->logical_pages = sftl->geo->lpages;
	info->disk_pages = sftl->geo->disk_pages;
	info->nr_runs = sftl->nr_runs;
	info->checkpoint_sequence = sftl->checkpoint_sequence;
	info->sequence = sftl->sequence;
	info->journal_sequence = sftl->journal_sequence;
	info->trim_pinned = bitmap_weight(sftl->trim_pinned, sftl->geo->blocks);
	info->blank_reuse = sftl_blank_reuse(sftl);
	info->native_trim = sftl->geo->native_trim;
	info->free_clean = 0;
	info->free_dirty = 0;
	info->free_retired = 0;
	info->free_unsummarized = 0;
	info->free_clean_bytes = 0;
	info->reclaim = sftl->ppn->ops->erase_block &&
			(!sftl->native_context ||
			 (sftl->checkpoint_ops && sftl->checkpoint_ops->account_retired));
	info->can_save = sftl->checkpoint_ops && sftl->ppn->ops->erase_block &&
			 (sftl->checkpoint_ops->prepare_save ||
			  sftl->checkpoint_ops->prepare_native || sftl->checkpoint_ops->install);
	info->saves = sftl->saves;
	info->reclaimed = sftl->reclaimed;
	info->gc_victims = sftl->gc_victims;
	info->gc_moved = sftl->gc_moved;
	info->package_retired = bitmap_weight(sftl->package_retired, sftl->geo->blocks);
	info->refresh_due = bitmap_weight(sftl->refresh_due, sftl->geo->blocks);
	info->refreshed = sftl->refresh_moved;
	for (block = 1; block < sftl->geo->subblocks; block++) {
		if (!test_bit(block, sftl->used) && sftl_blank_site(sftl, block)) {
			info->free_clean++;
			info->free_clean_bytes += (u64)(sftl_slots(sftl, sftl->lanes[block]) -
							sftl_footer_chunks(sftl)) * SFTL_CHUNK;
		}
		if (block >= sftl->geo->vfl_first || test_bit(block, sftl->used) ||
		    !sftl->lanes[block] || sftl_block_has_live_mapping(sftl, block))
			continue;
		/* The saved roles of iOS's free blocks: retired (9) or dirty (2). */
		if (sftl->native_context && sftl->roles[block] == SFTL_DIRTY_FREE)
			info->free_retired++;
		else if (sftl->native_context && sftl->roles[block] == 2)
			info->free_unsummarized++;
		/* The head reads blank; the claim still probes both ends. */
		if (test_bit(block, sftl->candidates) && sftl_dirty_free_site(sftl, block))
			info->free_dirty++;
	}
}
EXPORT_SYMBOL_GPL(apple_sftl_get_info);

bool apple_sftl_block_has_live_mapping(struct apple_sftl *sftl, u32 block)
{
	bool mapped;

	if (!sftl || block >= sftl->geo->blocks)
		return false;
	mutex_lock(&sftl->lock);
	mapped = sftl_block_has_live_mapping(sftl, block);
	mutex_unlock(&sftl->lock);
	return mapped;
}
EXPORT_SYMBOL_GPL(apple_sftl_block_has_live_mapping);

static int sftl_snapshot_locked(struct apple_sftl *sftl, size_t max_bytes,
			struct apple_sftl_snapshot **out)
{
	struct apple_sftl_snapshot *snapshot;
	size_t map_bytes, context_bytes;
	u32 i = 0;
	unsigned int chunk;
	int ret = 0;

	if (!out)
		return -EINVAL;
	*out = NULL;
	if (!sftl)
		return -EINVAL;
	if (sftl->failed) {
		ret = -EIO;
		goto unlock;
	}
	map_bytes = array_size(sftl->nr_runs, sizeof(*snapshot->runs));
	context_bytes = array_size(sftl->context.count, sizeof(*snapshot->opaque));
	if (map_bytes > max_bytes || context_bytes > max_bytes - map_bytes) {
		ret = -ENOSPC;
		goto unlock;
	}
	snapshot = kzalloc(sizeof(*snapshot), GFP_KERNEL);
	if (!snapshot) {
		ret = -ENOMEM;
		goto unlock;
	}
	snapshot->runs = kvzalloc(map_bytes, GFP_KERNEL);
	snapshot->opaque = kvzalloc(context_bytes, GFP_KERNEL);
	if (!snapshot->runs || !snapshot->opaque) {
		ret = -ENOMEM;
		goto failed;
	}
	sftl_copy_map(sftl, snapshot);
	for (i = 0; i < sftl->context.count; i++) {
		const struct sftl_record *reference = &sftl->context.items[i];
		struct apple_sftl_context_record *record = &snapshot->opaque[i];

		ret = sftl_read_cached(sftl, reference->address, &chunk);
		if (ret) {
			sftl->failed = true;
			goto failed;
		}
		if (sftl_stamp(sftl->oob + chunk * SFTL_META) != reference->stamp) {
			ret = -EBADMSG;
			sftl->failed = true;
			goto failed;
		}
		memcpy(record->meta, sftl->oob + chunk * SFTL_META, SFTL_META);
		memcpy(record->data, sftl->page + chunk * SFTL_CHUNK, SFTL_CHUNK);
	}
	snapshot->nr_opaque = sftl->context.count;
	if (sftl->closed_user_seq) {
		ret = apple_sftl_account_user_seq(snapshot, sftl->closed_user_seq);
		if (ret)
			goto failed;
	}
	*out = snapshot;
	goto unlock;
failed:
	apple_sftl_snapshot_free(snapshot);
unlock:
	return ret;
}
int apple_sftl_snapshot(struct apple_sftl *sftl, size_t max_bytes,
			struct apple_sftl_snapshot **out)
{
	int ret;

	if (!sftl || !out) {
		if (out)
			*out = NULL;
		return -EINVAL;
	}
	/* Snapshot extents use the 64 GB address layout of the reclaim planner. */
	if (!sftl->geo->writer) {
		*out = NULL;
		return -EOPNOTSUPP;
	}
	mutex_lock(&sftl->lock);
	ret = sftl_snapshot_locked(sftl, max_bytes, out);
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_snapshot);
