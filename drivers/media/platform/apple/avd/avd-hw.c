// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A11 Video Decoder, first-generation AVD ("Rose").
 *
 * The AP talks only to the local Cortex-M3. The M3 fetches a parameter
 * packet using a separate DMA engine and programs the decoder pipes. All
 * addresses in a message are either 32-bit IOVAs or offsets in the M3's
 * local address space, never physical addresses of host memory.
 */

#include <crypto/sha2.h>
#include <linux/bitfield.h>
#include <linux/firmware.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/unaligned.h>

#include "avd.h"

#define AVD_DMA_TCM_WINDOW	0x20
#define AVD_DMA_CORE_WINDOW	0x24

#define AVD_ITCM		0x0000
#define AVD_DTCM		0x8000
#define AVD_TCM_SIZE		SZ_16K
#define AVD_CPU_RUN		0x10008
#define AVD_CPU_IRQ_ENABLE	0x10010
#define AVD_AP_IRQ_ENABLE	0x10028
#define AVD_AP_IRQ_ACK		0x1002c
#define AVD_TX_STATUS		0x10030
#define AVD_TX_DATA		0x10034
#define AVD_RX_STATUS		0x1003c
#define AVD_RX_DATA		0x10044
#define AVD_TX_URGENT_STATUS	0x10048
#define AVD_RX_URGENT_STATUS	0x10054
#define AVD_FIFO_RESET		BIT(0)
#define AVD_FIFO_FULL		BIT(16)
#define AVD_FIFO_EMPTY		BIT(17)

#define AVD_CORE_STATUS		0x3034
#define AVD_DMA_CHANNEL(n)	(0xc040 + (n) * 0x40)
#define AVD_DMA_INIT		BIT(27)
#define AVD_DMA_CONFIG(n)	(0xc708 + (n) * 4)
#define AVD_RESET		0x0
#define AVD_RESET_ALL		GENMASK(3, 0)
#define AVD_PIPE_ENABLE		0xc

/* Firmware-local DTCM layout. The AP uses the first command and frame slots. */
#define AVD_LOCAL_DTCM		0xa8000
#define AVD_REPLIES		0xa848c
#define AVD_NUM_REPLIES		64
#define AVD_COMMAND		0xa9aec
#define AVD_FRAME		0xa9dc0
#define AVD_MSG_WORDS		20
#define AVD_MSG_SIZE		(AVD_MSG_WORDS * sizeof(u32))
#define AVD_MSG_OP		GENMASK(4, 0)
#define AVD_MSG_STATUS		GENMASK(8, 5)
#define AVD_MSG_CLIENT		GENMASK(31, 16)
#define AVD_OP_INIT		0
#define AVD_OP_DECODE		1
#define AVD_OP_DONE		4
#define AVD_STATUS_ACCEPTED	1

#define AVD_INIT_TIMEOUT_US	100000
#define AVD_FRAME_TIMEOUT_US	500000

/* AppleAVD __TEXT,__const in the T8015 20H392 kernelcache. */
const struct avd_variant avd_t8015 = {
	.fw_offset = 0xf3f0,
	.fw_size = 0x37ac,
	.fw_version = 0x0cf84884,
	.fw_hash = {
		0x54, 0x36, 0x7d, 0x4e, 0x24, 0x05, 0xc1, 0xff,
		0xc6, 0xf9, 0x41, 0x31, 0x72, 0xe8, 0x36, 0xf1,
		0x31, 0x22, 0x98, 0x05, 0xa6, 0xba, 0xc8, 0xff,
		0x32, 0xc7, 0x34, 0xfc, 0x79, 0xc5, 0xac, 0xbc,
	},
};

static bool avd_firmware_valid(struct avd_dev *avd, const struct firmware *fw)
{
	const struct avd_variant *v = avd->variant;
	u8 hash[SHA256_DIGEST_SIZE];
	const u8 *image;

	/* This section contains images for several incompatible M3s. */
	if (v->fw_size > AVD_TCM_SIZE || v->fw_offset < 16 ||
	    v->fw_offset > fw->size || v->fw_size > fw->size - v->fw_offset)
		return false;

	image = fw->data + v->fw_offset;
	if (get_unaligned_le32(image - 16) != v->fw_size ||
	    get_unaligned_le32(image - 12) != v->fw_version)
		return false;

	sha256(image, v->fw_size, hash);
	return !memcmp(hash, v->fw_hash, sizeof(hash));
}

static void avd_reset(struct avd_dev *avd)
{
	/* Stop the DMA masters before any of the job's mappings can go away. */
	writel(AVD_RESET_ALL, avd->reset + AVD_RESET);
	readl(avd->reset + AVD_RESET);
	writel(0, avd->reset + AVD_RESET);
	readl(avd->reset + AVD_RESET);
	avd->running = false;
}

static int avd_send(struct avd_dev *avd, const u32 *msg)
{
	void __iomem *slot = avd->cpu + AVD_DTCM + (AVD_COMMAND - AVD_LOCAL_DTCM);
	unsigned int i;
	u32 status;
	int ret;

	ret = readl_poll_timeout(avd->cpu + AVD_TX_STATUS, status,
				 !(status & AVD_FIFO_FULL), 10, AVD_INIT_TIMEOUT_US);
	if (ret)
		return ret;

	for (i = 0; i < AVD_MSG_WORDS; i++)
		writel_relaxed(msg[i], slot + i * 4);
	writel(AVD_COMMAND, avd->cpu + AVD_TX_DATA);
	return 0;
}

static int avd_recv(struct avd_dev *avd, u32 op, u32 frame_id)
{
	void __iomem *reply;
	u32 status, addr, word, id;
	unsigned int timeout = op == AVD_OP_INIT ? AVD_INIT_TIMEOUT_US :
						  AVD_FRAME_TIMEOUT_US;
	int ret;

	/*
	 * A single job is in flight. Poll the reply FIFO in process context
	 * with host interrupts masked, including while starting the M3.
	 */
	ret = readl_poll_timeout(avd->cpu + AVD_RX_STATUS, status,
				 !(status & AVD_FIFO_EMPTY), 50, timeout);
	if (ret) {
		dev_dbg(avd->dev, "timeout waiting for op %u, FIFO %#x\n", op, status);
		return ret;
	}

	addr = readl(avd->cpu + AVD_RX_DATA);
	writel(BIT(3), avd->cpu + AVD_AP_IRQ_ACK);
	if (addr < AVD_REPLIES ||
	    addr >= AVD_REPLIES + AVD_NUM_REPLIES * AVD_MSG_SIZE ||
	    (addr - AVD_REPLIES) % AVD_MSG_SIZE)
		return -EPROTO;

	reply = avd->cpu + AVD_DTCM + (addr - AVD_LOCAL_DTCM);
	word = readl(reply);
	dev_dbg(avd->dev, "op %u, reply %#x at %#x\n", op, word, addr);
	if (FIELD_GET(AVD_MSG_OP, word) != op || word & AVD_MSG_CLIENT)
		return -EPROTO;

	status = FIELD_GET(AVD_MSG_STATUS, word);
	if (op == AVD_OP_DONE) {
		id = readl(reply + 4);
		if (id != frame_id)
			return -EPROTO;
		if (!status)
			return 0;
	} else {
		if (op == AVD_OP_DECODE && readl(reply + 12) != frame_id)
			return -EPROTO;
		if (status == AVD_STATUS_ACCEPTED)
			return 0;
	}

	dev_err_ratelimited(avd->dev, "firmware op %u frame %u failed: status %u, reply %#x\n",
			    op, frame_id, status, word);
	return -EIO;
}

static void avd_init_pipes(struct avd_dev *avd)
{
	unsigned int i;

	writel(1, avd->reset + AVD_PIPE_ENABLE);
	for (i = 0; i < 25; i++) {
		if (i == 10)
			continue;
		writel(AVD_DMA_INIT, avd->decoder + AVD_DMA_CHANNEL(i));
	}
	writel(AVD_DMA_INIT, avd->decoder + AVD_DMA_CHANNEL(27));
	for (i = 0; i < 16; i++)
		writel(7, avd->decoder + AVD_DMA_CONFIG(i));
	writel(AVD_DMA_INIT, avd->decoder + AVD_DMA_CHANNEL(10));
}

static int avd_boot(struct avd_dev *avd)
{
	const struct avd_variant *v = avd->variant;
	const u8 *image = avd->fw_image;
	u32 msg[AVD_MSG_WORDS] = { AVD_OP_INIT };
	unsigned int i;
	int ret;

	readl(avd->decoder + AVD_CORE_STATUS);
	writel(0x3ff, avd->control);

	/* TCM only accepts word accesses. Reset the reply ring and queue indices. */
	for (i = 0; i < AVD_TCM_SIZE; i += 4)
		writel_relaxed(0, avd->cpu + AVD_DTCM + i);
	for (i = 0; i < v->fw_size; i += 4)
		writel_relaxed(get_unaligned_le32(image + i), avd->cpu + AVD_ITCM + i);
	for (; i < AVD_TCM_SIZE; i += 4)
		writel_relaxed(0, avd->cpu + AVD_ITCM + i);

	writel(0xe, avd->cpu + AVD_CPU_RUN);
	writel(0, avd->cpu + AVD_CPU_IRQ_ENABLE);
	writel(0, avd->cpu + AVD_AP_IRQ_ENABLE);
	writel(AVD_FIFO_RESET, avd->cpu + AVD_TX_STATUS);
	writel(AVD_FIFO_RESET, avd->cpu + AVD_TX_URGENT_STATUS);
	writel(AVD_FIFO_RESET, avd->cpu + AVD_RX_STATUS);
	writel(AVD_FIFO_RESET, avd->cpu + AVD_RX_URGENT_STATUS);
	writel(BIT(1), avd->cpu + AVD_CPU_IRQ_ENABLE);
	writel(1, avd->cpu + AVD_CPU_RUN);

	/* The parameter engine takes local bus windows in units of 16 bytes. */
	writel((avd->dma_base + 0x10000) >> 4, avd->dma + AVD_DMA_TCM_WINDOW);
	writel((avd->dma_base + 0x90000) >> 4, avd->dma + AVD_DMA_CORE_WINDOW);
	avd_init_pipes(avd);

	ret = avd_send(avd, msg);
	if (!ret)
		ret = avd_recv(avd, AVD_OP_INIT, 0);
	if (ret) {
		dev_err_ratelimited(avd->dev, "AVD firmware init failed (%d)\n", ret);
		avd_reset(avd);
		return ret;
	}
	avd->running = true;
	return 0;
}

/*
 * Each DMA record starts with a transfer descriptor. Bits 31:18 count
 * words minus two, bits 17:3 select the local destination. The hardware
 * consumes the first word and copies the remaining words to that address.
 */
static u32 avd_transfer(u32 dst, u32 bytes)
{
	return ((bytes / 4 - 2) << 18) | (dst & GENMASK(17, 3)) | BIT(0);
}

static int avd_submit(struct avd_dev *avd, const struct avd_mem *params)
{
	u32 msg[AVD_MSG_WORDS] = { AVD_OP_DECODE };
	u8 *data = params->cpu;
	u32 dma = params->dma;
	u16 slices = get_unaligned_le16(data + 26);
	u32 tiles = get_unaligned_le32(data + 28);
	unsigned int bank, i;
	int ret;

	put_unaligned_le32(avd_transfer(AVD_FRAME, 0xb98), data);
	put_unaligned_le32(0x4ffc5001, data + 0xb98);
	put_unaligned_le32(0x4ffc5001, data + 0x1b9c);
	for (i = 0; i < slices; i++)
		put_unaligned_le32(avd_transfer(AVD_FRAME + 0xb98, AVD_SLICE_SIZE),
				   data + AVD_SLICE_BASE + i * AVD_SLICE_SIZE);
	for (bank = 0; bank < 2; bank++) {
		u8 *base = data + AVD_TILE_BASE + bank * AVD_TILE_BANK_SIZE;
		u16 count = tiles >> (16 * bank);

		for (i = 0; i < count; i++)
			put_unaligned_le32(avd_transfer(AVD_FRAME + 0xe08, AVD_TILE_SIZE),
					   base + i * AVD_TILE_SIZE);
	}

	/* Slot zero, client zero, one picture at a time. */
	msg[2] = dma;
	msg[3] = ++avd->frame_id;
	msg[4] = (u32)slices << 16 | 3;
	msg[5] = tiles;
	msg[6] = AVD_FRAME + 0x24;
	msg[7] = dma + 0xb98;
	msg[8] = AVD_FRAME + 0x48;
	msg[9] = dma + 0x1b9c;
	msg[10] = dma + AVD_SLICE_BASE;
	msg[11] = dma + AVD_TILE_BASE;
	msg[12] = dma + AVD_TILE_BASE + AVD_TILE_BANK_SIZE;
	msg[13] = AVD_FRAME + 0x84;
	msg[14] = AVD_FRAME + 0xb20;
	msg[15] = AVD_FRAME + 0xb7c;

	dma_wmb();
	ret = avd_send(avd, msg);
	if (!ret)
		ret = avd_recv(avd, AVD_OP_DECODE, avd->frame_id);
	/* The command ACK precedes the actual end of DMA. */
	if (!ret)
		ret = avd_recv(avd, AVD_OP_DONE, avd->frame_id);
	if (ret) {
		dev_err_ratelimited(avd->dev, "frame %u failed (%d)\n", avd->frame_id, ret);
		avd_reset(avd);
	}
	return ret;
}

int avd_hw_decode(struct avd_ctx *ctx)
{
	struct avd_dev *avd = ctx->avd;
	int ret;

	ret = pm_runtime_resume_and_get(avd->dev);
	if (ret < 0)
		return ret;
	if (!avd->running)
		ret = avd_boot(avd);
	if (!ret)
		ret = avd_submit(avd, &ctx->params);
	pm_runtime_put_autosuspend(avd->dev);
	return ret;
}

int avd_hw_suspend(struct device *dev)
{
	struct avd_dev *avd = dev_get_drvdata(dev);

	if (avd->running)
		avd_reset(avd);
	return 0;
}

int avd_hw_init(struct avd_dev *avd, struct platform_device *pdev)
{
	struct device *dev = avd->dev;
	const struct firmware *fw;
	struct iommu_domain *domain;
	const char *name;
	struct resource *res;
	int ret;

	domain = iommu_get_domain_for_dev(dev);
	if (!domain || !iommu_is_dma_domain(domain))
		return dev_err_probe(dev, -ENODEV, "AVD needs address translation\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	avd->control = devm_platform_ioremap_resource_byname(pdev, "control");
	if (IS_ERR(avd->control))
		return PTR_ERR(avd->control);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dma");
	avd->dma = devm_ioremap_resource(dev, res);
	if (IS_ERR(avd->dma))
		return PTR_ERR(avd->dma);
	avd->dma_base = res->start;
	avd->cpu = devm_platform_ioremap_resource_byname(pdev, "cpu");
	if (IS_ERR(avd->cpu))
		return PTR_ERR(avd->cpu);
	avd->decoder = devm_platform_ioremap_resource_byname(pdev, "decoder");
	if (IS_ERR(avd->decoder))
		return PTR_ERR(avd->decoder);
	avd->reset = devm_platform_ioremap_resource_byname(pdev, "reset");
	if (IS_ERR(avd->reset))
		return PTR_ERR(avd->reset);

	ret = device_property_read_string(dev, "firmware-name", &name);
	if (ret)
		return ret;
	ret = request_firmware(&fw, name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot load %s\n", name);
	if (!avd_firmware_valid(avd, fw)) {
		release_firmware(fw);
		return dev_err_probe(dev, -EINVAL, "invalid A11 M3 image in %s\n", name);
	}

	/* Keep only the M3 image, not the rest of the section. */
	avd->fw_image = devm_kmemdup(dev, fw->data + avd->variant->fw_offset,
				     avd->variant->fw_size, GFP_KERNEL);
	release_firmware(fw);
	if (!avd->fw_image)
		return -ENOMEM;

	pm_runtime_set_autosuspend_delay(dev, 500);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	return 0;
}

void avd_hw_remove(struct avd_dev *avd)
{
	pm_runtime_disable(avd->dev);
	if (avd->running)
		avd_reset(avd);
	pm_runtime_dont_use_autosuspend(avd->dev);
}
