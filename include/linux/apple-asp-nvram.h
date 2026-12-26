/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Kernel-internal bridge for scoped Apple NVRAM SEP Anti-Replay Token (ART)
 * commits on Apple A8/T7000 devices.
 *
 * /dev/asp0n8 remains unconditionally read-only to userspace. Only asp.c may
 * emit ASP_CMD_OP_WRITE_NVRAM (0x46), and only through commit_sep_art() after
 * independently validating the live 8 KiB NVRAM image, verifying the incoming
 * SEP-captured DER ART against the live token and subcounter allowlist,
 * flushing the ANS write cache, and verifying a byte-for-byte read-back.
 */
#ifndef _LINUX_APPLE_ASP_NVRAM_H
#define _LINUX_APPLE_ASP_NVRAM_H

#include <linux/bits.h>
#include <linux/types.h>

struct module;

#define APPLE_NVRAM_SIZE		8192U
#define APPLE_NVRAM_LBA_SIZE		4096U
#define APPLE_NVRAM_SECTORS		2U
#define APPLE_NVRAM_ART_MAX		2048U
#define APPLE_NVRAM_MIN_HEADROOM	64U

/* Bitmask positions for ART subcounter tags 0xc0..0xdf (bit = tag - 0xc0). */
#define APPLE_ART_TAG_C0	BIT(0)
#define APPLE_ART_TAG_C1	BIT(1)
#define APPLE_ART_TAG_C2	BIT(2)
#define APPLE_ART_TAG_C3	BIT(3)

/*
 * Dual-boot safe allowlist: only c1 and c3 (the two subcounters Apple's own
 * iPadOS moves during normal no-passcode/unlock flows and verified on J97
 * Tests 2 & 3). c0 (catacomb counter), c2, and opaque fields c8..db are
 * strictly forbidden in shared-NVRAM mode.
 */
#define APPLE_ART_ALLOW_DUALBOOT	(APPLE_ART_TAG_C1 | APPLE_ART_TAG_C3)

enum apple_nvram_art_stage {
	APPLE_NVRAM_STAGE_OK = 0,
	APPLE_NVRAM_STAGE_READ,
	APPLE_NVRAM_STAGE_PARSE_LIVE,
	APPLE_NVRAM_STAGE_PARSE_CAND,
	APPLE_NVRAM_STAGE_POLICY,
	APPLE_NVRAM_STAGE_BUILD,
	APPLE_NVRAM_STAGE_WRITE,
	APPLE_NVRAM_STAGE_FLUSH,
	APPLE_NVRAM_STAGE_READBACK,
	APPLE_NVRAM_STAGE_MISMATCH,
};

struct apple_nvram_art_info {
	u32 old_nvram_gen;
	u32 new_nvram_gen;
	u64 old_counter;
	u64 new_counter;
	u32 moved_mask;
	u32 stage;
	bool unchanged;
	bool non_subcounter_changed;
};

struct apple_asp_nvram_ops {
	struct module *owner;
	int (*read_sep_art)(void *priv, u8 *der_out, size_t der_cap,
			    size_t *der_len_out);
	int (*commit_sep_art)(void *priv, const u8 *der, size_t der_len,
			      u32 allow_mask,
			      struct apple_nvram_art_info *info);
};

#if IS_ENABLED(CONFIG_APPLE_SEP_A9)
int apple_sep_a9_nvram_register(const struct apple_asp_nvram_ops *ops,
				void *priv);
void apple_sep_a9_nvram_unregister(void *priv);
#else
static inline int apple_sep_a9_nvram_register(
	const struct apple_asp_nvram_ops *ops, void *priv)
{
	return 0;
}

static inline void apple_sep_a9_nvram_unregister(void *priv)
{
}
#endif

#endif /* _LINUX_APPLE_ASP_NVRAM_H */
