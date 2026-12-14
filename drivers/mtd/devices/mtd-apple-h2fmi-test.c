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

/* The N42 profile parses, addresses like the P105 16 GB one and stays read-only. */
static void h2fmi_n42_geometry_test(struct kunit *test)
{
	u8 params[H2FMI_PARAMS_SIZE];
	struct h2fmi_geometry g;
	u32 row;

	h2fmi_test_params(params, ppn_n42);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_EQ(test, g.caus, 2U);
	KUNIT_EXPECT_EQ(test, g.blocks, 1056U);
	KUNIT_EXPECT_EQ(test, g.slc_pages, 128U);
	KUNIT_EXPECT_FALSE(test, h2fmi_geometry_writable(&g));
	/* The package takes 49 alone as erased, on any SoC (linux#333). */
	KUNIT_EXPECT_TRUE(test, h2fmi_clean_by_status_package(&g));
	KUNIT_EXPECT_EQ(test, h2fmi_bad_block_bytes(&g), 132U);
	KUNIT_ASSERT_EQ(test, h2fmi_page_row(&g, 1, 1055, 255, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0xc1fffU);
	KUNIT_EXPECT_EQ(test, h2fmi_page_row(&g, 0, 1056, 0, &row), -EINVAL);
	KUNIT_ASSERT_EQ(test, h2fmi_slc_row(&g, 1, 1055, 127, &row), 0);
	KUNIT_EXPECT_EQ(test, row, 0x8c1f7fU);

	h2fmi_test_params(params, ppn_16gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_TRUE(test, h2fmi_geometry_writable(&g));
	KUNIT_EXPECT_FALSE(test, h2fmi_clean_by_status_package(&g));
	h2fmi_test_params(params, ppn_64gb);
	KUNIT_ASSERT_EQ(test, h2fmi_parse_geometry(params, sizeof(params), &g), 0);
	KUNIT_EXPECT_TRUE(test, h2fmi_geometry_writable(&g));
	KUNIT_EXPECT_FALSE(test, h2fmi_clean_by_status_package(&g));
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
	raw[H2FMI_CHUNK_LO] = 0xff;
	raw[H2FMI_PAGE_RAW - 1] = 0x7f;
	KUNIT_EXPECT_FALSE(test, h2fmi_raw_page_erased(PPN_ST_ERASED, raw));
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

/* The CDMA words of a page read: FMI0 data is request 0, FMI1 data 2. */
static void h2fmi_cdma_test(struct kunit *test)
{
	__le32 cmds[CDMA_CMD_BYTES / sizeof(__le32)] = { };
	u32 v;

	KUNIT_ASSERT_EQ(test, h2fmi_cdma_dcr(0, 4, 32, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x58U);
	KUNIT_ASSERT_EQ(test, h2fmi_cdma_dcr(2, 4, 32, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x20058U);
	KUNIT_ASSERT_EQ(test, h2fmi_cdma_dcr(2, 4, 1, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x20008U);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_dcr(0x40, 4, 32, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_dcr(0, 3, 32, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_dcr(0, 4, 64, &v), -EINVAL);

	/* Sixteen 1024-byte sectors, then the 64-byte tail as one. */
	KUNIT_EXPECT_EQ(test, H2FMI_DMA_BODY + H2FMI_DMA_TAIL, H2FMI_PAGE_RAW);
	KUNIT_ASSERT_EQ(test, h2fmi_data_size(H2FMI_DMA_BODY, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x40010U);
	KUNIT_ASSERT_EQ(test, h2fmi_data_size(H2FMI_DMA_TAIL, &v), 0);
	KUNIT_EXPECT_EQ(test, v, 0x4001U);
	KUNIT_EXPECT_EQ(test, h2fmi_data_size(1026, &v), -EINVAL);
	KUNIT_EXPECT_EQ(test, h2fmi_data_size(0, &v), -EINVAL);

	KUNIT_ASSERT_EQ(test, h2fmi_cdma_rx_commands(cmds, 0x9000, 0x80123000, 16384), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[0]), 0x9020U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[1]), 0x06000103U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[2]), 0x80123000U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[3]), 16384U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[8]), 0x9040U);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cmds[9]), 0U);
	KUNIT_EXPECT_EQ(test, h2fmi_cdma_rx_commands(cmds, 0x9000, 0x80123000, 0), -EINVAL);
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
	KUNIT_CASE(h2fmi_sdr_facts_test),
	KUNIT_CASE(h2fmi_cdma_test),
	{}
};

static struct kunit_suite h2fmi_test_suite = {
	.name = "apple-h2fmi",
	.test_cases = h2fmi_test_cases,
};

kunit_test_suite(h2fmi_test_suite);

MODULE_LICENSE("GPL");
