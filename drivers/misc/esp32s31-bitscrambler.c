// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/esp32s31-bitscrambler.h>
#include <linux/esp32s31-gdma.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

/*
 * S31 TRM ch.5 lists the BitScrambler address. The BitScrambler chapter
 * is pending. Register semantics follow IDF bitscrambler_ll.h and
 * instruction and LUT formatting follows bitscrambler_load_program().
 */
#define TX_INST_SELECT		0x00
#define TX_INST_WRITE		0x04
#define TX_LUT_SELECT		0x10
#define TX_LUT_WRITE		0x14
#define TX_TRAILING_BITS	0x20
#define TX_CONTROL		0x28
#define TX_STATE		0x30
#define SYSTEM			0xf8

#define TX_ENABLE		BIT(0)
#define TX_HALT			BIT(2)
#define TX_EOF_ON_WRITE		BIT(3)
#define TX_NO_PREFETCH		BIT(5)
#define TX_HALT_IGNORE_WRITES	BIT(6)
#define TX_READ_DUMMY		BIT(7)
#define TX_FIFO_RESET		BIT(8)
#define TX_IDLE			BIT(0)
#define TX_EOF_TRACE_CLEAR	BIT(31)
#define SYSTEM_LOOPBACK		BIT(0)
#define SYSTEM_REG_CLOCK	BIT(31)

#define SELECT_RX		GENMASK(4, 0)
#define SELECT_TX		GENMASK(9, 5)
#define SELECT_GPSPI3		3
#define LUT_WIDTH		GENMASK(12, 11)
#define MEM_LP_ENABLE		BIT(2)
#define MEM_LP_FORCE		BIT(3)

#define MAX_INSTRUCTIONS	8
#define INST_WORDS		9
/* The IDF assembler describes a 2048 x 8-bit LUT, written as 512 words. */
#define MAX_LUT_WORDS		512
#define HEADER_SIZE		12
#define MAX_PROGRAM_SIZE	(HEADER_SIZE + (MAX_INSTRUCTIONS * INST_WORDS + MAX_LUT_WORDS) * 4)

struct bs_header {
	u8 version;
	u8 hw_revision;
	u8 header_words;
	u8 instructions;
	__le16 lut_words;
	u8 lut_width;
	u8 prefetch;
	__le16 trailing_bits;
	u8 eof_on_read;
	u8 reserved;
};

struct s31_bitscrambler {
	void __iomem *base;
	void __iomem *select;
	void __iomem *memory;
	u32 saved_memory;
	struct dma_chan *dma;
	struct mutex lock;
};

struct s31_bs_transfer {
	struct completion done;
	struct dmaengine_result result;
};

static int s31_bs_load(struct s31_bitscrambler *bs, const u8 *program, size_t size,
		       u32 *control)
{
	const struct bs_header *header = (const void *)program;
	const u8 *words = program + HEADER_SIZE;
	unsigned int count, lut, i, j;
	u32 value;

	if (size < HEADER_SIZE || header->version != 1 || header->hw_revision ||
	    header->header_words != HEADER_SIZE / 4 || header->reserved ||
	    !header->instructions || header->instructions > MAX_INSTRUCTIONS ||
	    header->lut_width > 2 || header->prefetch > 1 || header->eof_on_read > 1)
		return -EINVAL;

	count = header->instructions;
	lut = le16_to_cpu(header->lut_words);
	if (lut > MAX_LUT_WORDS || size != HEADER_SIZE + (count * INST_WORDS + lut) * 4)
		return -EINVAL;

	/* Scrub unused instruction slots before executing an unrelated program. */
	for (i = 0; i < MAX_INSTRUCTIONS; i++) {
		for (j = 0; j < INST_WORDS; j++) {
			value = i < count ? get_unaligned_le32(words) : 0;
			writel(i | (j << 3), bs->base + TX_INST_SELECT);
			writel(value, bs->base + TX_INST_WRITE);
			if (i < count)
				words += 4;
		}
	}

	/* The APB writes 32-bit LUT words independent of the program's lookup width. */
	for (i = 0; i < MAX_LUT_WORDS; i++) {
		writel(FIELD_PREP(LUT_WIDTH, 2) | i, bs->base + TX_LUT_SELECT);
		writel(i < lut ? get_unaligned_le32(words + i * 4) : 0,
		       bs->base + TX_LUT_WRITE);
	}
	writel(FIELD_PREP(LUT_WIDTH, header->lut_width), bs->base + TX_LUT_SELECT);
	writel(le16_to_cpu(header->trailing_bits), bs->base + TX_TRAILING_BITS);

	*control = TX_ENABLE | TX_HALT_IGNORE_WRITES | TX_READ_DUMMY;
	if (!header->prefetch)
		*control |= TX_NO_PREFETCH;
	if (!header->eof_on_read)
		*control |= TX_EOF_ON_WRITE;
	return 0;
}

static void s31_bs_dma_done(void *arg, const struct dmaengine_result *result)
{
	struct s31_bs_transfer *transfer = arg;

	transfer->result = *result;
	complete(&transfer->done);
}

static int s31_bs_execute(struct s31_bitscrambler *bs, const u8 *program,
			  size_t program_len, dma_addr_t dst, size_t *dst_len,
			  dma_addr_t src, size_t src_len)
{
	struct dma_async_tx_descriptor *desc;
	struct s31_bs_transfer transfer;
	u32 control, status, saved_select;
	dma_cookie_t cookie;
	long wait;
	int ret, stop;

	ret = s31_bs_load(bs, program, program_len, &control);
	if (ret)
		return ret;

	/* Match IDF bitscrambler_loopback_run(): reset, arm both DMA halves, run. */
	writel(control | TX_HALT, bs->base + TX_CONTROL);
	ret = readl_poll_timeout(bs->base + TX_STATE, status, status & TX_IDLE, 1, 1000);
	if (ret)
		return ret;
	writel(control | TX_HALT | TX_FIFO_RESET, bs->base + TX_CONTROL);
	writel(control | TX_HALT, bs->base + TX_CONTROL);
	writel(TX_EOF_TRACE_CLEAR, bs->base + TX_STATE);

	desc = esp32s31_gdma_prep_bitscrambler(bs->dma, dst, *dst_len,
					       src, src_len,
					       DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!desc)
		return -ENOMEM;

	init_completion(&transfer.done);
	desc->callback_result = s31_bs_dma_done;
	desc->callback_param = &transfer;
	cookie = dmaengine_submit(desc);
	ret = dma_submit_error(cookie);
	if (ret)
		return ret;

	saved_select = readl(bs->select);
	writel((saved_select & ~(SELECT_RX | SELECT_TX)) |
	       FIELD_PREP(SELECT_RX, SELECT_GPSPI3) |
	       FIELD_PREP(SELECT_TX, SELECT_GPSPI3), bs->select);
	writel(SYSTEM_REG_CLOCK | SYSTEM_LOOPBACK, bs->base + SYSTEM);
	dma_async_issue_pending(bs->dma);
	writel(control, bs->base + TX_CONTROL);

	/* Bound execution of a microcode image that never emits EOF. */
	wait = wait_for_completion_interruptible_timeout(&transfer.done,
							 msecs_to_jiffies(25));
	if (wait < 0) {
		ret = wait;
	} else if (!wait) {
		ret = -ETIMEDOUT;
	} else if (transfer.result.result != DMA_TRANS_NOERROR ||
		   transfer.result.residue > *dst_len) {
		ret = -EIO;
	} else {
		*dst_len -= transfer.result.residue;
	}
	writel(control | TX_HALT, bs->base + TX_CONTROL);
	stop = dmaengine_terminate_sync(bs->dma);
	writel(saved_select, bs->select);
	writel(SYSTEM_REG_CLOCK, bs->base + SYSTEM);
	return ret ? ret : stop;
}

static struct platform_driver s31_bs_driver;

int esp32s31_bitscrambler_run(struct device *dev, const void *program,
			      size_t program_len, const void *src,
			      size_t src_len, void *dst, size_t *dst_len)
{
	struct s31_bitscrambler *bs;
	struct device *dma_dev;
	dma_addr_t src_dma, dst_dma;
	void *src_buf, *dst_buf;
	size_t cap;
	int ret = -ENODEV;

	if (!dev || !program || !src || !dst || !dst_len ||
	    !src_len || !*dst_len || src_len > SZ_4K || *dst_len > SZ_4K ||
	    program_len < HEADER_SIZE || program_len > MAX_PROGRAM_SIZE)
		return -EINVAL;

	cap = *dst_len;
	device_lock(dev);
	if (dev->driver != &s31_bs_driver.driver) {
		device_unlock(dev);
		return -ENODEV;
	}
	bs = dev_get_drvdata(dev);
	ret = mutex_lock_interruptible(&bs->lock);
	if (ret) {
		device_unlock(dev);
		return ret;
	}

	dma_dev = dmaengine_get_dma_device(bs->dma);
	src_buf = dma_alloc_noncoherent(dma_dev, src_len, &src_dma,
					DMA_TO_DEVICE, GFP_KERNEL);
	if (!src_buf) {
		ret = -ENOMEM;
		goto out_unlock;
	}
	memcpy(src_buf, src, src_len);

	dst_buf = dma_alloc_noncoherent(dma_dev, cap, &dst_dma,
					DMA_FROM_DEVICE, GFP_KERNEL);
	if (!dst_buf) {
		ret = -ENOMEM;
		goto out_src;
	}
	memset(dst_buf, 0, cap);

	dma_sync_single_for_device(dma_dev, src_dma, src_len, DMA_TO_DEVICE);
	dma_sync_single_for_device(dma_dev, dst_dma, cap, DMA_FROM_DEVICE);
	ret = s31_bs_execute(bs, program, program_len, dst_dma, dst_len,
			     src_dma, src_len);
	dma_sync_single_for_cpu(dma_dev, dst_dma, cap, DMA_FROM_DEVICE);
	dma_sync_single_for_cpu(dma_dev, src_dma, src_len, DMA_TO_DEVICE);
	if (!ret)
		memcpy(dst, dst_buf, *dst_len);
	dma_free_noncoherent(dma_dev, cap, dst_buf, dst_dma, DMA_FROM_DEVICE);
out_src:
	dma_free_noncoherent(dma_dev, src_len, src_buf, src_dma, DMA_TO_DEVICE);
out_unlock:
	mutex_unlock(&bs->lock);
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_bitscrambler_run);

static void s31_bs_restore_memory(void *data)
{
	struct s31_bitscrambler *bs = data;

	writel(TX_HALT, bs->base + TX_CONTROL);
	writel(0, bs->base + SYSTEM);
	writel(bs->saved_memory, bs->memory);
}

static int s31_bs_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dma_slave_config config = {
		.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
		.src_maxburst = 8,
		.dst_maxburst = 8,
	};
	struct s31_bitscrambler *bs;
	struct reset_control *rst;
	struct clk *clk;
	int ret;

	bs = devm_kzalloc(dev, sizeof(*bs), GFP_KERNEL);
	if (!bs)
		return -ENOMEM;
	mutex_init(&bs->lock);

	bs->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(bs->base))
		return PTR_ERR(bs->base);
	bs->select = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(bs->select))
		return PTR_ERR(bs->select);
	bs->memory = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(bs->memory))
		return PTR_ERR(bs->memory);
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "clock unavailable\n");
	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "reset unavailable\n");
	ret = reset_control_reset(rst);
	if (ret)
		return ret;

	/* IDF bitscrambler_ll_mem_power_by_pmu() enables the instruction/LUT SRAM. */
	bs->saved_memory = readl(bs->memory);
	writel(bs->saved_memory & ~(MEM_LP_ENABLE | MEM_LP_FORCE), bs->memory);
	ret = devm_add_action_or_reset(dev, s31_bs_restore_memory, bs);
	if (ret)
		return ret;
	writel(SYSTEM_REG_CLOCK, bs->base + SYSTEM);
	writel(TX_HALT, bs->base + TX_CONTROL);

	bs->dma = devm_dma_request_chan(dev, "loopback");
	if (IS_ERR(bs->dma))
		return dev_err_probe(dev, PTR_ERR(bs->dma), "AXI DMA channel unavailable\n");
	ret = dmaengine_slave_config(bs->dma, &config);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, bs);
	return 0;
}

static const struct of_device_id s31_bs_of_match[] = {
	{ .compatible = "espressif,esp32s31-bitscrambler" },
	{ }
};
MODULE_DEVICE_TABLE(of, s31_bs_of_match);

static struct platform_driver s31_bs_driver = {
	.probe = s31_bs_probe,
	.driver = {
		.name = "esp32s31-bitscrambler",
		.of_match_table = s31_bs_of_match,
	},
};
module_platform_driver(s31_bs_driver);

MODULE_DESCRIPTION("Espressif ESP32-S31 BitScrambler");
MODULE_LICENSE("GPL");
