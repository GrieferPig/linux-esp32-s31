/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_SFTL_H
#define _APPLE_SFTL_H

#include <linux/types.h>
#include <linux/mtd/apple-ppn.h>

#include "apple-sftl-reclaim.h"

struct apple_sftl;
struct apple_sftl_save;

enum apple_sftl_retired_phase {
	APPLE_SFTL_PREPARE_RETIRED,
	APPLE_SFTL_FINISH_RETIRED,
};

/*
 * The native policy completes a planned accounting image in memory. The
 * core owns all I/O, verification and retirement of the old generation.
 * A compact-format backend can provide its own atomic reserve/install pair.
 * install returns independently read, caller-owned bytes. On an ambiguous
 * mutation the writer stops until a fresh recovery.
 */
struct apple_sftl_checkpoint_ops {
	/* Alongside reserve and read_native_stats this stages a new native
	 * context group. The old active site is discovered from durable pages.
	 */
	apple_sftl_prepare_accounting prepare_native;
	/* Read the live native statistics after the base page has committed.
	 * ID 255 is 88 bytes and ID 254 is 464. Return bytes copied or errno.
	 */
	int (*read_native_stats)(void *priv, u32 id, u8 *data, size_t bytes);
	/* Reconcile the observed releases with the policy's runtime state
	 * before the donor can be reused. The image is borrowed for this call.
	 */
	int (*finish_native)(void *priv, const struct apple_sftl_checkpoint *runtime,
			     u32 old_context, u32 unused_context, u32 donor);
	/* Direct reuse of an already dirty-free native donor. PREPARE verifies
	 * current ownership without changing media. FINISH reconciles the
	 * verified erase and wear in the runtime ledger before the first write.
	 */
	int (*account_retired)(void *priv, u32 block, u16 old_wear, u16 new_wear,
			       enum apple_sftl_retired_phase phase);
	/* Pure reservation proposal. On native media return two fresh sites
	 * from the runtime allocation policy, or an error before any mutation.
	 */
	int (*reserve)(void *priv, u32 *blocks, u32 *nr_blocks);
	int (*install)(void *priv, const struct apple_sftl_checkpoint *image,
		       struct apple_sftl_checkpoint **readback);
	/* With account_retired only: a native save that moves no data into a
	 * single site, under a base that names it and at most one blank spare
	 * (names = 1 or 2). The core has built the image from the live
	 * map, valid counts included, and owns site choice, I/O, the cold
	 * verification and the erase of the previous site. The policy completes
	 * the saved block table, read counts and user sequences, or refuses.
	 */
	int (*prepare_save)(void *priv, struct apple_sftl_checkpoint *image,
			    const struct apple_sftl_save *save);
};

/* What the core knows of one superblock when it saves (prepare_save). */
struct apple_sftl_save_block {
	u16 wear;		/* runtime wear, after the writer's erases */
	u8 summary;		/* flags byte of its summary, 0 when it has none */
	bool fixed;		/* not a data superblock the writer may own */
	bool written;		/* opened by the writer since the selected save */
	bool closed;		/* ... and closed with a summary */
	bool erased;		/* erased and verified by the writer since then */
	bool blank_head;	/* first page blank at load and not written since */
};

struct apple_sftl_save {
	const struct apple_sftl_save_block *blocks;
	u32 nr_blocks;
	u32 site;		/* the new generation's site, its base page first */
	u32 old_site;		/* the selected generation's, erased after the save */
	/* A blank site the new base names after site and the save leaves
	 * unused, as 13G36 reserves two; 0 when the base names one.
	 */
	u32 spare;
	/* The selected base's second name, when it has one and it is neither
	 * site nor spare now: blank, or since filled with data by iOS. 0 if none.
	 */
	u32 old_spare;
	/* Set by a policy that refuses with -EBADMSG: the block whose entry it
	 * cannot save, and that entry's type. Either may be NULL.
	 */
	u32 *refused_block;
	u8 *refused_type;
};

void apple_sftl_set_checkpoint_ops(struct apple_sftl *sftl,
				   const struct apple_sftl_checkpoint_ops *ops, void *priv);
/* The layout's own policy for media whose provider brings none. */
const struct apple_sftl_checkpoint_ops *apple_sftl_layout_checkpoint_ops(struct apple_sftl *sftl);
extern const struct apple_sftl_checkpoint_ops apple_sftl_12h321_checkpoint_ops;

struct apple_sftl_info {
	bool read_only;
	bool fenced_write;
	u8 lpp;			/* 4 KiB chunks a page */
	u32 logical_pages;
	u32 disk_pages;
	u32 nr_runs;
	u32 trim_pinned;
	bool blank_reuse;	/* blank dirty-free blocks are erased and reused */
	u32 free_clean;		/* blank blocks the writer may open as they are */
	u32 free_dirty;		/* dirty-free blocks with a blank head, for blank reuse */
	u32 free_retired;	/* native: blocks saved dirty-free (9) that no map references */
	u32 free_unsummarized;	/* native: blocks saved dirty (2) that no map references */
	u64 free_clean_bytes;	/* what the clean blocks hold, summaries left out */
	bool reclaim;		/* retired blocks may be erased and reused */
	bool can_save;		/* the writer can publish a checkpoint */
	u32 saves;		/* checkpoints this writer published */
	u32 reclaimed;		/* retired blocks it erased and reused */
	u32 gc_victims;		/* partly live blocks it compacted */
	u32 gc_moved;		/* logical pages those compactions moved */
	u32 package_retired;	/* blocks whose first page the package retired (45) */
	u32 refresh_due;	/* blocks with a page the package wants rewritten (42) */
	u32 refreshed;		/* such blocks whose live pages the writer moved */
	bool native_trim;	/* the layout's own FTL replays the TRIM records Linux writes */
	u64 checkpoint_sequence;
	u64 sequence;
	u64 journal_sequence;
};

int apple_sftl_load(struct apple_ppn *provider, struct apple_sftl **out);
void apple_sftl_free(struct apple_sftl *sftl);
int apple_sftl_read(struct apple_sftl *sftl, u32 logical_page, u8 *data);
void apple_sftl_prefetch(struct apple_sftl *sftl, const u32 *logical, unsigned int count);
int apple_sftl_write(struct apple_sftl *sftl, u32 logical_page,
		     const u8 *data, unsigned int count);
int apple_sftl_trim(struct apple_sftl *sftl, u32 logical_page, unsigned int count);
int apple_sftl_seal(struct apple_sftl *sftl);
int apple_sftl_check_save(struct apple_sftl *sftl);
int apple_sftl_flush(struct apple_sftl *sftl);
void apple_sftl_get_info(struct apple_sftl *sftl, struct apple_sftl_info *info);
bool apple_sftl_block_has_live_mapping(struct apple_sftl *sftl, u32 block);

#endif
