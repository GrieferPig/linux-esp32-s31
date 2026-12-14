// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include <linux/module.h>
#include <linux/mtd/apple-ppn-access.h>

#include "mtd-apple-h2fmi.h"

static const u32 ppn_16gb[] = {
	2, 4, 1064, 11, 256, 128, 8, 1, 2, 16448,
};

static const u32 ppn_64gb[] = {
	8, 3, 2088, 12, 128, 64, 7, 1, 2, 16448,
};

/* iPhone 5 (N42) SanDisk package, from the live 12H321 ADT. */
static const u32 ppn_n42[] = {
	2, 4, 1056, 11, 256, 128, 8, 1, 2, 16448,
};

static void h2fmi_test_params(u8 *params, const u32 *fields)
{
	int i;

	memset(params, 0, H2FMI_PARAMS_SIZE);
	memcpy(params, "PPN Device Info", sizeof("PPN Device Info") - 1);
	for (i = 0; i < ARRAY_SIZE(ppn_64gb); i++)
		put_unaligned_le32(fields[i], params + 0x10 + i * sizeof(u32));
}

static void h2fmi_geometry_test(struct kunit *test)
{
	u8 params[H2FMI_PARAMS_SIZE];
	struct h2fmi_geometry g;

	h2fmi_test_params(params, ppn_16gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_EQ(test, g.caus, 2U);
	KUNIT_EXPECT_EQ(test, g.slc_pages, 128U);
	KUNIT_EXPECT_EQ(test, (u64)g.blocks * g.pages * H2FMI_PAGE_DATA, 4462739456ULL);
	h2fmi_test_params(params, ppn_64gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_EQ(test, g.caus, 8U);
	KUNIT_EXPECT_EQ(test, g.slc_pages, 64U);
	KUNIT_EXPECT_EQ(test, (u64)g.blocks * g.pages * H2FMI_PAGE_DATA, 4378853376ULL);
	KUNIT_EXPECT_EQ(test, 2ULL * g.caus * g.blocks * g.pages * H2FMI_PAGE_DATA,
			70061654016ULL);
}

/* The N42 profile parses, addresses like the P105 16 GB one, is programmed
 * and erased, and keeps block 0 and its BFN and VFL tail 1046..1055.
 */
static void h2fmi_n42_geometry_test(struct kunit *test)
{
	u8 params[H2FMI_PARAMS_SIZE];
	struct h2fmi_geometry g;
	unsigned int b;
	u32 row;

	h2fmi_test_params(params, ppn_n42);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_EQ(test, g.caus, 2U);
	KUNIT_EXPECT_EQ(test, g.blocks, 1056U);
	KUNIT_EXPECT_EQ(test, g.slc_pages, 128U);
	KUNIT_EXPECT_TRUE(test, h2fmi_geometry_writable(&g));
	/* Measured writable on the S5L8950X only: the iPad mini 1 reads it. */
	KUNIT_EXPECT_TRUE(test, h2fmi_instance_writable(&g, true));
	KUNIT_EXPECT_FALSE(test, h2fmi_instance_writable(&g, false));
	/* The package takes 49 alone as erased, on any SoC (linux#333). */
	KUNIT_EXPECT_TRUE(test, h2fmi_clean_by_status_package(&g));
	KUNIT_EXPECT_EQ(test, h2fmi_bad_block_bytes(&g), 132U);
	KUNIT_EXPECT_EQ(test, h2fmi_program_block_limit(&g), 1046U);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_block_limit(&g), 1046U);
	KUNIT_ASSERT_EQ(test, h2fmi_page_row(&g, 1, 1055, 255, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0xc1fffU);
	KUNIT_EXPECT_EQ(test, h2fmi_page_row(&g, 0, 1056, 0, &row), -EINVAL);
	KUNIT_ASSERT_EQ(test, h2fmi_slc_row(&g, 1, 1055, 127, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x8c1f7fU);

	/* Block 0 and the BFN and VFL tail 1046..1055: no program, no erase. */
	row = 0xdeadbeef;
	KUNIT_EXPECT_EQ(test, h2fmi_program_row(&g, 0, 0, 0, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 0, &row), -EPERM);
	for (b = 1046; b <= 1055; b++) {
		KUNIT_EXPECT_EQ(test, h2fmi_program_row(&g, 0, b, 0, &row), -EPERM);
		KUNIT_EXPECT_EQ(test, h2fmi_program_row(&g, 1, b, 255, &row), -EPERM);
		KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, b, &row), -EPERM);
		KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 1, b, &row), -EPERM);
	}
	KUNIT_EXPECT_EQ(test, h2fmi_program_row(&g, 0, 1056, 0, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 1056, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, row, 0xdeadbeefU);
	KUNIT_ASSERT_EQ(test, h2fmi_program_row(&g, 0, 1, 0, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x100U);
	KUNIT_ASSERT_EQ(test, h2fmi_program_row(&g, 1, 1045, 255, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0xc15ffU);
	/* Superblocks 1024..1045 are below the tail, unlike the P105 window. */
	KUNIT_ASSERT_EQ(test, h2fmi_erase_row(&g, 0, 1024, &row), 0);
	KUNIT_ASSERT_EQ(test, h2fmi_erase_row(&g, 1, 1045, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0xc1500U);

	h2fmi_test_params(params, ppn_16gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_TRUE(test, h2fmi_geometry_writable(&g));
	KUNIT_EXPECT_FALSE(test, h2fmi_clean_by_status_package(&g));
	KUNIT_EXPECT_TRUE(test, h2fmi_instance_writable(&g, false));
	/* The P105 limits are unchanged. */
	KUNIT_EXPECT_EQ(test, h2fmi_program_block_limit(&g), 1062U);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_block_limit(&g), 1032U);
	KUNIT_EXPECT_EQ(test, h2fmi_program_row(&g, 0, 1062, 0, &row), -EPERM);
	KUNIT_ASSERT_EQ(test, h2fmi_program_row(&g, 0, 1061, 0, &row), 0);
	h2fmi_test_params(params, ppn_64gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_TRUE(test, h2fmi_geometry_writable(&g));
	KUNIT_EXPECT_FALSE(test, h2fmi_clean_by_status_package(&g));
	KUNIT_EXPECT_EQ(test, h2fmi_program_block_limit(&g), 2086U);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_block_limit(&g), 2056U);
}

static void h2fmi_invalid_geometry_test(struct kunit *test)
{
	u8 params[H2FMI_PARAMS_SIZE];
	struct h2fmi_geometry g, sentinel;
	int i;

	memset(&sentinel, 0xa5, sizeof(sentinel));
	for (i = 0; i < ARRAY_SIZE(ppn_64gb); i++) {
		h2fmi_test_params(params, ppn_64gb);
		put_unaligned_le32(0, params + 0x10 + i * sizeof(u32));
		g = sentinel;
		KUNIT_EXPECT_LT(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
		KUNIT_EXPECT_MEMEQ(test, &g, &sentinel, sizeof(g));
	}
	h2fmi_test_params(params, ppn_64gb);
	KUNIT_EXPECT_EQ(test, h2fmi_parse_geometry(params, sizeof(params) - 1, &g), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_parse_geometry(params, 0, &g), -EINVAL);
	params[0] ^= 1;
	KUNIT_EXPECT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), -EINVAL);
}

static void h2fmi_row_test(struct kunit *test)
{
	u8 params[H2FMI_PARAMS_SIZE];
	struct h2fmi_geometry g;
	u32 row, previous = 0;
	unsigned int cau, block, page;

	h2fmi_test_params(params, ppn_64gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_ASSERT_EQ(test, h2fmi_page_row(&g, 0, 2048, 0, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x40000U);
	KUNIT_ASSERT_EQ(test, h2fmi_page_row(&g, 1, 0, 0, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x80000U);
	for (cau = 0; cau < g.caus; cau++) {
		for (block = 0; block < g.blocks; block++) {
			for (page = 0; page < g.pages; page++) {
				h2fmi_page_row(&g, cau, block, page, &row);
				if (cau || block || page) {
					if (row <= previous) {
						KUNIT_FAIL(test, "PPN row alias");
						return;
					}
				}
				previous = row;
			}
		}
	}
	KUNIT_EXPECT_EQ(test, previous, 0x3c13ffU);
	row = 0xdeadbeef;
	KUNIT_EXPECT_EQ(test, h2fmi_page_row(&g, 8, 0, 0, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_page_row(&g, 0, 2088, 0, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_page_row(&g, 0, 0, 128, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, row, 0xdeadbeefU);
	h2fmi_test_params(params, ppn_16gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_ASSERT_EQ(test, h2fmi_page_row(&g, 1, 1063, 255, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0xc27ffU);
}

static void h2fmi_erase_row_test(struct kunit *test)
{
	u8 params[H2FMI_PARAMS_SIZE];
	struct h2fmi_geometry g;
	u32 row = 0xdeadbeef;

	h2fmi_test_params(params, ppn_16gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_TRUE(test, h2fmi_erase_geometry_valid(&g));
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 2, 1, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 1064, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 0, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 1, 1032, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 1, 1063, &row), -EPERM);
	KUNIT_ASSERT_EQ(test, h2fmi_erase_row(&g, 0, 1, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x100U);
	KUNIT_ASSERT_EQ(test, h2fmi_erase_row(&g, 1, 1031, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0xc0700U);
	g.slc_pages = 64;
	KUNIT_EXPECT_FALSE(test, h2fmi_erase_geometry_valid(&g));
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 1, &row), -EOPNOTSUPP);
	row = 0xdeadbeef;
	h2fmi_test_params(params, ppn_64gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_TRUE(test, h2fmi_erase_geometry_valid(&g));
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 8, 1, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 2088, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 0, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 7, 2056, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 7, 2086, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 7, 2087, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, row, 0xdeadbeefU);
	KUNIT_ASSERT_EQ(test, h2fmi_erase_row(&g, 0, 2048, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x40000U);
	KUNIT_ASSERT_EQ(test, h2fmi_erase_row(&g, 1, 1, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x80080U);
}

static void h2fmi_slc_row_test(struct kunit *test)
{
	u8 params[H2FMI_PARAMS_SIZE];
	struct h2fmi_geometry g;
	u32 row, previous = 0;
	unsigned int cau, block, page;

	h2fmi_test_params(params, ppn_64gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_ASSERT_EQ(test, h2fmi_slc_row(&g, 0, 2087, 0, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x441380U);
	for (cau = 0; cau < g.caus; cau++) {
		for (block = 0; block < g.blocks; block++) {
			for (page = 0; page < g.slc_pages; page++) {
				h2fmi_slc_row(&g, cau, block, page, &row);
				if (row <= previous || !(row & 0x400000)) {
					KUNIT_FAIL(test, "PPN SLC row alias or mode bit lost");
					return;
				}
				previous = row;
			}
		}
	}
	KUNIT_EXPECT_EQ(test, previous, 0x7c13bfU);
	row = 0xdeadbeef;
	KUNIT_EXPECT_EQ(test, h2fmi_slc_row(&g, 8, 0, 0, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_slc_row(&g, 0, 2088, 0, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_slc_row(&g, 0, 0, 64, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, row, 0xdeadbeefU);
	h2fmi_test_params(params, ppn_16gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_ASSERT_EQ(test, h2fmi_slc_row(&g, 1, 1063, 127, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x8c277fU);
	KUNIT_EXPECT_EQ(test, h2fmi_slc_row(&g, 0, 0, 128, &row), -EINVAL);
}

static void h2fmi_raw_page_erased_test(struct kunit *test)
{
	u8 *raw = kunit_kmalloc(test, H2FMI_PAGE_RAW, GFP_KERNEL);
	unsigned int status;

	KUNIT_ASSERT_NOT_NULL(test, raw);
	memset(raw, 0xff, H2FMI_PAGE_RAW);
	for (status = 0; status <= 0xff; status++)
		KUNIT_EXPECT_EQ(test, h2fmi_raw_page_erased(status, raw),
				status == PPN_ST_ERASED);
	raw[H2FMI_CHUNK_LO] = 0xfe;
	KUNIT_EXPECT_FALSE(test, h2fmi_raw_page_erased(PPN_ST_ERASED, raw));
	/* The bounded check takes isolated erased-cell disturb. */
	KUNIT_EXPECT_TRUE(test, h2fmi_raw_page_erased_bounded(PPN_ST_ERASED, raw,
							      H2FMI_CLEAN_MAX_NON_FF_BYTES,
							      H2FMI_CLEAN_MAX_ZERO_BITS));
	KUNIT_EXPECT_FALSE(test, h2fmi_raw_page_erased_bounded(PPN_ST_GOOD, raw,
							       H2FMI_CLEAN_MAX_NON_FF_BYTES,
							       H2FMI_CLEAN_MAX_ZERO_BITS));
	KUNIT_EXPECT_FALSE(test, h2fmi_raw_page_erased_bounded(PPN_ST_ERASED, raw, 0,
							       H2FMI_CLEAN_MAX_ZERO_BITS));
	raw[H2FMI_CHUNK_LO] = 0xff;
	raw[H2FMI_PAGE_RAW - 1] = 0x7f;
	KUNIT_EXPECT_FALSE(test, h2fmi_raw_page_erased(PPN_ST_ERASED, raw));
	KUNIT_EXPECT_TRUE(test, h2fmi_raw_page_erased_bounded(PPN_ST_ERASED, raw,
							      H2FMI_CLEAN_MAX_NON_FF_BYTES,
							      H2FMI_CLEAN_MAX_ZERO_BITS));
	/* A programmed or torn page is refused: too many bits, or bytes. */
	memset(raw, 0x00, 3);
	KUNIT_EXPECT_FALSE(test, h2fmi_raw_page_erased_bounded(PPN_ST_ERASED, raw,
							       H2FMI_CLEAN_MAX_NON_FF_BYTES,
							       H2FMI_CLEAN_MAX_ZERO_BITS));
	memset(raw, 0xff, H2FMI_PAGE_RAW);
	memset(raw, 0xfe, H2FMI_CLEAN_MAX_NON_FF_BYTES + 1);
	KUNIT_EXPECT_FALSE(test, h2fmi_raw_page_erased_bounded(PPN_ST_ERASED, raw,
							       H2FMI_CLEAN_MAX_NON_FF_BYTES,
							       H2FMI_CLEAN_MAX_ZERO_BITS));
}

static void h2fmi_status_test(struct kunit *test)
{
	unsigned int status;

	for (status = 0; status <= 0xff; status++) {
		int result = h2fmi_page_status(status);

		if (status == PPN_ST_GOOD || status == PPN_ST_ERASED)
			KUNIT_EXPECT_EQ(test, result, 0);
		else if (status == PPN_ST_REFRESH)
			KUNIT_EXPECT_EQ(test, result, 1);
		else
			KUNIT_EXPECT_EQ(test, result, -EBADMSG);
	}
}

static void h2fmi_program_status_test(struct kunit *test)
{
	unsigned int status;

	for (status = 0; status <= 0xff; status++) {
		bool ready = status & 0x40;
		bool failed = status & 0x11;

		KUNIT_EXPECT_EQ(test, h2fmi_program_status(status),
				ready && !failed ? 0 : -EIO);
	}
}

static void h2fmi_erase_status_test(struct kunit *test)
{
	unsigned int queued, completed;

	for (queued = 0; queued <= 0xff; queued++)
		for (completed = 0; completed <= 0xff; completed += 0x11) {
			bool pass = (queued & 0x40) && !(queued & 0x10) &&
				    (completed & 0x40) && !(completed & 0x10);

			KUNIT_EXPECT_EQ(test, h2fmi_erase_status(queued, completed), pass ? 0 : -EIO);
		}
	/* The statuses seen on devices: all passes. */
	KUNIT_EXPECT_EQ(test, h2fmi_erase_status(0x40, 0x40), 0);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_status(0x44, 0x40), 0);	/* iPhone 5, SanDisk */
	KUNIT_EXPECT_EQ(test, h2fmi_erase_status(0x64, 0x40), 0);	/* iPad mini 1, 64 GB Hynix */
	KUNIT_EXPECT_EQ(test, h2fmi_erase_status(0x50, 0x40), -EIO);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_status(0x40, 0x50), -EIO);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_status(0x00, 0x40), -EIO);
}

static void h2fmi_raw_write_ownership_test(struct kunit *test)
{
	struct apple_ppn_access access;
	bool writer;
	int ret;

	apple_ppn_access_init(&access);
	KUNIT_ASSERT_EQ(test, apple_ppn_begin_raw_write(&access), 0);
	/* An SFTL claim cannot pass the write lock until raw readback ends. */
	writer = down_write_trylock(&access.lock);
	if (writer)
		up_write(&access.lock);
	KUNIT_EXPECT_FALSE(test, writer);
	apple_ppn_end_raw_write(&access);

	KUNIT_ASSERT_EQ(test, apple_ppn_claim_sftl(&access), 0);
	KUNIT_EXPECT_EQ(test, apple_ppn_claim_sftl(&access), -EBUSY);
	ret = apple_ppn_begin_raw_write(&access);
	if (!ret)
		apple_ppn_end_raw_write(&access);
	KUNIT_EXPECT_EQ(test, ret, -EBUSY);
	apple_ppn_release_sftl(&access);

	KUNIT_ASSERT_EQ(test, apple_ppn_begin_raw_write(&access), 0);
	apple_ppn_end_raw_write(&access);
	KUNIT_ASSERT_EQ(test, apple_ppn_claim_sftl(&access), 0);
	apple_ppn_release_sftl(&access);
}

/* SDR bring-up facts from Cascadia's PIO driver for both package profiles. */
static void h2fmi_sdr_facts_test(struct kunit *test)
{
	static const u8 ppn_155[H2FMI_ID_SIZE] = { 'P', 'P', 'N', 1, 5, 5, 0, 0 };
	u8 params[H2FMI_PARAMS_SIZE], id[H2FMI_ID_SIZE];
	struct h2fmi_geometry g;
	u32 addr0, addr1;

	KUNIT_EXPECT_TRUE(test, h2fmi_ppn_id(ppn_155));
	memcpy(id, ppn_155, sizeof(id));
	id[5] = 7;
	KUNIT_EXPECT_TRUE(test, h2fmi_ppn_id(id));
	id[4] = 4;
	KUNIT_EXPECT_FALSE(test, h2fmi_ppn_id(id));
	memcpy(id, ppn_155, sizeof(id));
	id[2] = 'X';
	KUNIT_EXPECT_FALSE(test, h2fmi_ppn_id(id));

	h2fmi_test_params(params, ppn_16gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_EQ(test, h2fmi_bad_block_bytes(&g), 133U);
	h2fmi_test_params(params, ppn_64gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_EQ(test, h2fmi_bad_block_bytes(&g), 261U);
	KUNIT_EXPECT_EQ(test, h2fmi_bad_block_feature(0), 0x84);
	KUNIT_EXPECT_EQ(test, h2fmi_bad_block_feature(7), 0x784);

	/* 0A <16448, column 0, row> 37 */
	h2fmi_full_address(0xc27ff, &addr0, &addr1);
	KUNIT_EXPECT_EQ(test, addr0, 0x4040U);
	KUNIT_EXPECT_EQ(test, addr1, 0xc27ffU);
	/* Four units of four sectors carry the whole raw page. */
	KUNIT_EXPECT_EQ(test, 4 * H2FMI_SDR_SECTOR, H2FMI_CHUNK_RAW);
	KUNIT_EXPECT_EQ(test, H2FMI_CHUNKS * H2FMI_CHUNK_RAW, H2FMI_PAGE_RAW);
}

static void h2fmi_ppn13_64gb_test(struct kunit *test)
{
	static const u32 ppn13_64gb[] = {
		4, 2, 2064, 12, 256, 128, 8, 1, 2, 8224,
	};
	static const u8 id13[H2FMI_ID_SIZE] = { 'P', 'P', 'N', 1, 3, 0, 0, 0 };
	static const u8 id15[H2FMI_ID_SIZE] = { 'P', 'P', 'N', 1, 5, 5, 0, 0 };
	u8 params[H2FMI_PARAMS_SIZE];
	struct h2fmi_geometry g;
	u8 *raw, *data_in, *data_out, oob_in[H2FMI_J2A_PAGE_OOB], oob_out[H2FMI_J2A_PAGE_OOB];
	u32 row, addr0, addr1, i;

	KUNIT_EXPECT_TRUE(test, h2fmi_ppn13_id(id13));
	KUNIT_EXPECT_FALSE(test, h2fmi_ppn13_id(id15));

	h2fmi_test_params(params, ppn13_64gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_ppn13_64gb_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_EQ(test, g.caus, 4U);
	KUNIT_EXPECT_EQ(test, g.blocks, 2064U);
	KUNIT_EXPECT_EQ(test, g.pages, 256U);
	KUNIT_EXPECT_EQ(test, g.slc_pages, 128U);
	KUNIT_EXPECT_TRUE(test, h2fmi_erase_geometry_valid(&g));

	/* Row fits in 3 bytes (22 bits = 8 page + 12 block + 2 cau, bit 22 = SLC). */
	KUNIT_ASSERT_EQ(test, h2fmi_page_row(&g, 3, 2063, 255, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x380fffU);
	KUNIT_EXPECT_LT(test, row, 1U << (8 * H2FMI_PPN13_ROW_BYTES));
	KUNIT_ASSERT_EQ(test, h2fmi_slc_row(&g, 0, 2061, 0, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x480d00U);
	KUNIT_EXPECT_LT(test, row, 1U << (8 * H2FMI_PPN13_ROW_BYTES));

	/* Erase protects block 0 and bootstrap window 2032..2063 (incl. VFL block 2061!). */
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 0, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 2032, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 0, 2061, &row), -EPERM);
	KUNIT_EXPECT_EQ(test, h2fmi_erase_row(&g, 3, 2063, &row), -EPERM);
	KUNIT_ASSERT_EQ(test, h2fmi_erase_row(&g, 0, 1, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x100U);
	KUNIT_ASSERT_EQ(test, h2fmi_erase_row(&g, 3, 2031, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x37ef00U);

	/* 7-byte full address: 8224 (0x2020) + 3-byte row. */
	h2fmi_full_address_raw(H2FMI_J2A_PAGE_RAW, 0x380fffU, &addr0, &addr1);
	KUNIT_EXPECT_EQ(test, addr0, 0x2020U);
	KUNIT_EXPECT_EQ(test, addr1, 0x380fffU);

	/* 2-chunk 8224 B raw split/join round-trip. */
	raw = kunit_kmalloc(test, H2FMI_J2A_PAGE_RAW, GFP_KERNEL);
	data_in = kunit_kmalloc(test, H2FMI_J2A_PAGE_DATA, GFP_KERNEL);
	data_out = kunit_kmalloc(test, H2FMI_J2A_PAGE_DATA, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	KUNIT_ASSERT_NOT_NULL(test, data_in);
	KUNIT_ASSERT_NOT_NULL(test, data_out);
	for (i = 0; i < H2FMI_J2A_PAGE_DATA; i++)
		data_in[i] = (u8)((i * 37 + 13) & 0xff);
	for (i = 0; i < H2FMI_J2A_PAGE_OOB; i++)
		oob_in[i] = (u8)(0xa0 + i);
	h2fmi_join_chunks(raw, data_in, oob_in, H2FMI_J2A_CHUNKS);
	KUNIT_EXPECT_MEMEQ(test, raw + H2FMI_CHUNK_LO, oob_in, H2FMI_CHUNK_META);
	KUNIT_EXPECT_MEMEQ(test, raw + H2FMI_CHUNK_RAW + H2FMI_CHUNK_LO,
			   oob_in + H2FMI_CHUNK_META, H2FMI_CHUNK_META);
	h2fmi_split_chunks(raw, data_out, oob_out, H2FMI_J2A_CHUNKS);
	KUNIT_EXPECT_MEMEQ(test, data_out, data_in, H2FMI_J2A_PAGE_DATA);
	KUNIT_EXPECT_MEMEQ(test, oob_out, oob_in, H2FMI_J2A_PAGE_OOB);
}

/* The values iBEC 12H321 programs for an FMI page transfer. */
static void h2fmi_cdma_test(struct kunit *test)
{
	__le32 cmds[CDMA_CMD_BYTES / sizeof(__le32)];
	u32 v = 0;

	/* dma_execute_cmd: request << 16, 4-byte words 0x8, burst 32 0x50, TX bit 1 */
	KUNIT_ASSERT_EQ(test, h2fmi_cdma_dcr(0, 4, 32, false, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x58U);
	KUNIT_ASSERT_EQ(test, h2fmi_cdma_dcr(2, 4, 32, false, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x20058U);
	KUNIT_ASSERT_EQ(test, h2fmi_cdma_dcr(2, 4, 1, false, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x20008U);
	KUNIT_ASSERT_EQ(test, h2fmi_cdma_dcr(2, 4, 32, true, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x2005aU);
	KUNIT_ASSERT_EQ(test, h2fmi_cdma_dcr(1, 1, 8, false, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x10030U);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_dcr(0, 3, 32, false, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_dcr(0, 4, 3, false, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_dcr(0, 4, 64, false, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_dcr(0x40, 4, 32, false, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, CDMA_CSR_START, 0x0b1c0009U);

	/* dma_continue_async: one segment that halts, then a zero command */
	memset(cmds, 0xa5, sizeof(cmds));
	KUNIT_ASSERT_EQ(test, h2fmi_cdma_commands(cmds, 0x9f000000, 0x80123000,
						  H2FMI_DMA_BODY, false), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[0]), 0x9f000020U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[1]), 0x06000103U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[2]), 0x80123000U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[3]), 16384U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[8]), 0x9f000040U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[9]), 0U);
	KUNIT_ASSERT_EQ(test, h2fmi_cdma_commands(cmds, 0x9f000000, 0x80123000,
						  H2FMI_DMA_BODY, true), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[1]), 0x0b000103U);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_commands(cmds, 0, 0, 0, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_commands(cmds, 0, 0, CDMA_SEGMENT_MAX + 1,
						  false), -EINVAL);

	/* FMI +0x34 in h2fmi_read_raw_page's two forms: sectors, then a short one */
	KUNIT_EXPECT_EQ(test, H2FMI_DMA_BODY + H2FMI_DMA_TAIL, H2FMI_PAGE_RAW);
	KUNIT_ASSERT_EQ(test, h2fmi_data_size(H2FMI_DMA_BODY, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x40010U);
	KUNIT_ASSERT_EQ(test, h2fmi_data_size(H2FMI_DMA_TAIL, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x4001U);
	KUNIT_ASSERT_EQ(test, h2fmi_data_size(1024, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x40001U);
	KUNIT_EXPECT_EQ(test, h2fmi_data_size(0, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_data_size(62, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_data_size(1026, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_data_size(1028, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_data_size(256 * 1024, &v), -EINVAL);
}

static struct kunit_case h2fmi_test_cases[] = {
	KUNIT_CASE(h2fmi_raw_write_ownership_test),
	KUNIT_CASE(h2fmi_geometry_test),
	KUNIT_CASE(h2fmi_n42_geometry_test),
	KUNIT_CASE(h2fmi_invalid_geometry_test),
	KUNIT_CASE(h2fmi_row_test),
	KUNIT_CASE(h2fmi_erase_row_test),
	KUNIT_CASE(h2fmi_raw_page_erased_test),
	KUNIT_CASE(h2fmi_status_test),
	KUNIT_CASE(h2fmi_slc_row_test),
	KUNIT_CASE(h2fmi_program_status_test),
	KUNIT_CASE(h2fmi_erase_status_test),
	KUNIT_CASE(h2fmi_sdr_facts_test),
	KUNIT_CASE(h2fmi_ppn13_64gb_test),
	KUNIT_CASE(h2fmi_cdma_test),
	{}
};

static struct kunit_suite h2fmi_test_suite = {
	.name = "apple-h2fmi",
	.test_cases = h2fmi_test_cases,
};

kunit_test_suite(h2fmi_test_suite);

MODULE_LICENSE("GPL");
