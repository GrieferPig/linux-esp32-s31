// SPDX-License-Identifier: GPL-2.0-only
/*
 * MTD access to ESP32-P4 NOR. The boot-provided lower XIP window remains
 * unchanged. A qualified part uses SPI1 commands from retained SRAM for
 * writes, erases, and reads above the XIP window.
 */

#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/io.h>
#include <linux/irqflags.h>
#include <linux/ktime.h>
#include <linux/of_address.h>
#include <linux/module.h>
#include <linux/mtd/mtd.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/soc/espressif/esp32p4.h>

#include "esp32_flash_geometry.h"

#define P4_EFUSE_RD_REPEAT_DATA1	0x5012d034U
#define P4_EFUSE_RD_REPEAT_ERR1	0x5012d180U
#define P4_EFUSE_CRYPT_COUNT	GENMASK(20, 18)
#define P4_L2_CACHE_CTRL	0x3ff10270U
#define P4_L2_SHUT_DMA		BIT(4)
#define P4_SPI1_DDR_CTRL	0x5008d0d4U
#define P4_SPI1_DDR_EN		BIT(0)
#define P4_NOR_GD25Q128		0xc84018U
#define P4_NOR_GD25Q256		0xc84019U

/* On-chip SRAM not used by either revision's 256 KiB L2 allocation. */
#define P4_RAM_START		0x4ff7d000u
#define P4_RAM_BUS		0x8ff7d000u
#define P4_RAM_SIZE		0x3000u
#define P4_RAM_PARK_OFFSET	0x30u
#define P4_RAM_CALL_OFFSET	0x1000u
#define P4_RAM_STACK(cpu)	(P4_RAM_BUS + ((cpu) ? 0x3000u : 0x2000u))
#define P4_RAM_FIFO		64u

struct p4_ram_call {
	u32 entered, release, exited;
	u32 opcode, address, length;
	u8 data[P4_RAM_FIFO];
};

extern char p4_ram_blob_start[], p4_ram_blob_end[];
asm(".pushsection .rodata.p4_nor_sram, \"a\"\n"
    ".global p4_ram_blob_start, p4_ram_blob_end\n"
    "p4_ram_blob_start:\n"
    ".incbin \"" "drivers/mtd/devices/p4-ram-worker.bin" "\"\n"
    "p4_ram_blob_end:\n"
    ".popsection\n");

static inline struct p4_ram_call *p4_ram_req(void)
{
	return (void *)(P4_RAM_BUS + P4_RAM_CALL_OFFSET);
}

static bool p4_ram_prepare(struct device *dev)
{
	struct device_node *np;
	struct resource res;
	u32 crypt_count, rev;
	bool valid;

	if (of_property_read_u32(of_chosen, "espressif,chip-revision", &rev) ||
	    (rev != 103 && (rev < 300 || rev > 302)))
		return false;
	/* Use both chips' data/error eFuse fields. Raw SPI does not implement
	 * inline decryption. DDR and L2-backed DMA must never enter this path.
	 */
	crypt_count = readl((void __iomem *)P4_EFUSE_RD_REPEAT_DATA1) &
		      P4_EFUSE_CRYPT_COUNT;
	if ((hweight32(crypt_count) & 1) ||
	    (readl((void __iomem *)P4_EFUSE_RD_REPEAT_ERR1) & P4_EFUSE_CRYPT_COUNT) ||
	    !(readl((void __iomem *)P4_L2_CACHE_CTRL) & P4_L2_SHUT_DMA) ||
	    (readl((void __iomem *)P4_SPI1_DDR_CTRL) & P4_SPI1_DDR_EN))
		return false;
	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!np)
		return false;
	valid = !of_address_to_resource(np, 0, &res) &&
		res.start == P4_RAM_BUS && resource_size(&res) == P4_RAM_SIZE &&
		of_property_read_bool(np, "no-map");
	of_node_put(np);
	if (!valid || p4_ram_blob_end - p4_ram_blob_start > SZ_4K)
		return false;
	memcpy_toio((void __iomem *)P4_RAM_BUS, p4_ram_blob_start,
		    p4_ram_blob_end - p4_ram_blob_start);
	memset_io((void __iomem *)p4_ram_req(), 0, sizeof(*p4_ram_req()));
	mb();
	dev_info(dev, "SPI1 SRAM command worker ready\n");
	return true;
}

static void p4_ram_peer(void *unused)
{
	void (*park)(struct p4_ram_call *, unsigned long) =
		(void *)(P4_RAM_START + P4_RAM_PARK_OFFSET);

	asm volatile("fence.i" ::: "memory");
	park(p4_ram_req(), P4_RAM_STACK(raw_smp_processor_id()));
}

static int p4_ram_access(u32 op, u32 addr, u8 *data, u32 len)
{
	int (*enter)(struct p4_ram_call *, unsigned long) = (void *)P4_RAM_START;
	struct p4_ram_call *req = p4_ram_req();
	unsigned long flags;
	bool queued = false;
	int cpu, peer, ret = 0;
	u64 deadline;

	cpus_read_lock();
	cpu = get_cpu();
	peer = cpu ^ 1;
	if (READ_ONCE(req->release) && !READ_ONCE(req->exited)) {
		ret = -EBUSY;
		goto out;
	}
	WRITE_ONCE(req->entered, 0);
	WRITE_ONCE(req->release, 0);
	WRITE_ONCE(req->exited, 0);
	req->opcode = op;
	req->address = addr;
	req->length = len;
	if (op == 0x12 || op == 0x02) {
		memset(req->data, 0xff, sizeof(req->data));
		memcpy(req->data, data, len);
	}
	mb();
	if (peer < nr_cpu_ids && cpu_online(peer)) {
		ret = smp_call_function_single(peer, p4_ram_peer, NULL, false);
		if (ret)
			goto out;
		queued = true;
		deadline = ktime_get_mono_fast_ns() + 100 * NSEC_PER_MSEC;
		while (!READ_ONCE(req->entered)) {
			if (ktime_get_mono_fast_ns() >= deadline) {
				ret = -ETIMEDOUT;
				goto release;
			}
			cpu_relax();
		}
	}
	local_irq_save(flags);
	asm volatile("fence.i" ::: "memory");
	ret = enter(req, P4_RAM_STACK(cpu));
	/* Restore the cache before unpark, and do not let the peer observe
	 * stale lower NOR XIP lines after a program or erase.
	 */
	if (op != 0x13 && op != 0x9f && addr < SZ_16M) {
		int cache_ret = esp32p4_flash_cache_invalidate(0x40000000U + addr,
							      len ? len : SZ_4K);

		if (!ret)
			ret = cache_ret;
	}
	local_irq_restore(flags);
	if (!ret && (op == 0x13 || op == 0x9f))
		memcpy(data, req->data, len);
release:
	if (queued) {
		WRITE_ONCE(req->release, 1);
		mb();
		if (READ_ONCE(req->entered)) {
			deadline = ktime_get_mono_fast_ns() + 100 * NSEC_PER_MSEC;
			while (!READ_ONCE(req->exited) &&
			       ktime_get_mono_fast_ns() < deadline)
				cpu_relax();
			if (!READ_ONCE(req->exited) && !ret)
				ret = -ETIMEDOUT;
		}
	}
out:
	put_cpu();
	cpus_read_unlock();
	return ret;
}

#define ESP32P4_FLASH_XIP_BASE			0x40000000U
#define ESP32P4_FLASH_XIP_SIZE			0x01000000U
struct esp32p4_flash {
	void __iomem *base;
	phys_addr_t phys_base;
	struct mtd_info mtd;
	struct mutex lock;
	u32 mapped_size;
};

static int esp32p4_flash_read(struct mtd_info *mtd, loff_t from, size_t len,
			      size_t *retlen, u_char *buf)
{
	struct esp32p4_flash *flash = container_of(mtd, struct esp32p4_flash, mtd);
	u32 bytes;
	int ret = 0;

	if (from < 0 || from > mtd->size || len > mtd->size - from)
		return -EINVAL;

	mutex_lock(&flash->lock);
	if (from < flash->mapped_size) {
		bytes = min_t(size_t, len, flash->mapped_size - from);
		memcpy_fromio(buf, flash->base + from, bytes);
		from += bytes;
		buf += bytes;
		len -= bytes;
		*retlen += bytes;
	}
	while (len) {
		bytes = min_t(size_t, len, P4_RAM_FIFO);
		ret = p4_ram_access(0x13, from, buf, bytes);
		if (ret)
			break;
		from += bytes;
		buf += bytes;
		len -= bytes;
		*retlen += bytes;
		cond_resched();
	}
	mutex_unlock(&flash->lock);
	return ret;
}

/*
 * TRM ch.9.3.3.1 External Memory Address Mapping: SPI NOR flash is mapped 1:1
 * in the 0x40000000..0x41000000 XIP aperture, so read-only filesystems such as
 * CramFS XIP can execute and read directly via flash->base without PSRAM copies.
 */
static int esp32p4_flash_point(struct mtd_info *mtd, loff_t from, size_t len,
			       size_t *retlen, void **virt,
			       resource_size_t *phys)
{
	struct esp32p4_flash *flash = container_of(mtd, struct esp32p4_flash, mtd);

	if (from < 0 || from >= flash->mapped_size || len > flash->mapped_size - from)
		return -EINVAL;

	*virt = (void __force *)(flash->base + from);
	if (phys)
		*phys = flash->phys_base + from;
	*retlen = len;
	return 0;
}

static int esp32p4_flash_unpoint(struct mtd_info *mtd, loff_t from, size_t len)
{
	return 0;
}

static int esp32p4_flash_write(struct mtd_info *mtd, loff_t to, size_t len,
			      size_t *retlen, const u_char *buf)
{
	struct esp32p4_flash *flash = container_of(mtd, struct esp32p4_flash, mtd);
	int ret = 0;

	if (to < 0 || to > mtd->size || len > mtd->size - to)
		return -EINVAL;

	mutex_lock(&flash->lock);
	while (len) {
		u32 bytes = min_t(size_t, len, P4_RAM_FIFO);

		bytes = min_t(u32, bytes, 256 - (to & 255));
		ret = p4_ram_access(to >= flash->mapped_size ? 0x12 : 0x02,
				    to, (u8 *)buf, bytes);
		if (ret)
			break;
		to += bytes;
		buf += bytes;
		len -= bytes;
		*retlen += bytes;
		cond_resched();
	}
	mutex_unlock(&flash->lock);
	return ret;
}

static int esp32p4_flash_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	struct esp32p4_flash *flash = container_of(mtd, struct esp32p4_flash, mtd);
	u64 offset = instr->addr, len = instr->len;
	int ret = 0;

	if (!len || offset >= mtd->size || len > mtd->size - offset ||
	    (offset & (mtd->erasesize - 1)) || (len & (mtd->erasesize - 1)))
		return -EINVAL;

	mutex_lock(&flash->lock);
	while (len) {
		ret = p4_ram_access(offset >= flash->mapped_size ? 0x21 : 0x20,
				    offset, NULL, 0);
		if (ret) {
			instr->fail_addr = offset;
			break;
		}
		offset += SZ_4K;
		len -= SZ_4K;
		cond_resched();
	}
	mutex_unlock(&flash->lock);
	return ret;
}

static int esp32p4_flash_probe(struct platform_device *pdev)
{
	struct esp32p4_flash *flash;
	struct resource *res;
	struct clk *clk;
	bool worker_ready, use_worker,
	     read_only = of_property_read_bool(pdev->dev.of_node, "read-only");
	u32 device_id, physical_size, mapped_size;
	u8 rdid[4];
	int ret;

	clk = devm_clk_get_optional_enabled(&pdev->dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(clk),
				     "failed to enable flash clock\n");

	flash = devm_kzalloc(&pdev->dev, sizeof(*flash), GFP_KERNEL);
	if (!flash)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return dev_err_probe(&pdev->dev, -EINVAL, "missing Flash MMU resource\n");
	if (res->start != ESP32P4_FLASH_XIP_BASE ||
	    resource_size(res) != ESP32P4_FLASH_XIP_SIZE)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "Flash MMU resource must be 0x%08x..0x%08x\n",
				     ESP32P4_FLASH_XIP_BASE,
				     ESP32P4_FLASH_XIP_BASE + ESP32P4_FLASH_XIP_SIZE);

	worker_ready = p4_ram_prepare(&pdev->dev);

	/* Prefer SPL's /chosen property; fall back to SRAM RDID for U-Boot 2ae92004. */
	ret = of_property_read_u32(of_chosen, "espressif,flash-jedec-id", &device_id);
	if (ret) {
		if (!worker_ready)
			return dev_err_probe(&pdev->dev, ret, "missing SPL JEDEC ID\n");
		ret = p4_ram_access(0x9f, 0, rdid, sizeof(rdid));
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "failed to read NOR JEDEC ID\n");
		device_id = ((u32)rdid[0] << 16) | ((u32)rdid[1] << 8) | rdid[2];
	}
	physical_size = esp32_flash_jedec_size(device_id);
	if (!physical_size)
		return dev_err_probe(&pdev->dev, -ENODEV, "unsupported JEDEC ID %#x\n",
				     device_id);
	dev_info(&pdev->dev, "JEDEC %06x: %u KiB physical, %u KiB XIP-accessible\n",
		 device_id, physical_size / SZ_1K, min_t(u32, physical_size, resource_size(res)) / SZ_1K);
	mapped_size = min_t(u32, physical_size, resource_size(res));

	/* GD25Q256 variants use dedicated 4-byte opcodes; density is not
	 * evidence that an unrelated 32 MiB chip supports them.
	 */
	use_worker = worker_ready &&
		     (device_id == P4_NOR_GD25Q128 || device_id == P4_NOR_GD25Q256);
	if (!use_worker && !read_only) {
		dev_warn(&pdev->dev, "raw SPI1 unavailable; keeping the mapped NOR read-only\n");
		read_only = true;
	}

	/* Kernel XIP text resides inside 0x40000000..0x41000000 in iomem_resource. */
	flash->base = devm_ioremap(&pdev->dev, res->start, mapped_size);
	if (!flash->base)
		return -ENOMEM;
	flash->phys_base = res->start;

	flash->mtd.type = MTD_NORFLASH;
	flash->mtd.flags = MTD_CAP_NORFLASH;
	if (read_only)
		flash->mtd.flags = (flash->mtd.flags & ~MTD_WRITEABLE) | MTD_NO_ERASE;
	flash->mapped_size = mapped_size;
	flash->mtd.size = use_worker && device_id == P4_NOR_GD25Q256 ?
			  physical_size : mapped_size;
	flash->mtd.erasesize = SZ_4K;
	flash->mtd.writesize = 1;
	flash->mtd.writebufsize = 1;
	flash->mtd._read = esp32p4_flash_read;
	flash->mtd._point = esp32p4_flash_point;
	flash->mtd._unpoint = esp32p4_flash_unpoint;
	if (!read_only) {
		flash->mtd._write = esp32p4_flash_write;
		flash->mtd._erase = esp32p4_flash_erase;
	}
	flash->mtd.owner = THIS_MODULE;
	flash->mtd.dev.parent = &pdev->dev;
	flash->mtd.name = dev_name(&pdev->dev);
	mutex_init(&flash->lock);
	mtd_set_of_node(&flash->mtd, pdev->dev.of_node);

	ret = mtd_device_parse_register(&flash->mtd, NULL, NULL, NULL, 0);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "failed to register MTD device\n");

	platform_set_drvdata(pdev, flash);
	{
		void __iomem *clk_reg = ioremap(0x500e6030, 4);
		void __iomem *s0 = ioremap(0x5008c000, 0x190);

		if (clk_reg && s0) {
			u32 clk00 = readl(clk_reg);
			u32 ctrl = readl(s0 + 0x08);
			u32 cali = readl(s0 + 0x180);
			u32 dmode = readl(s0 + 0x184) & 0x7;
			u32 dnum = readl(s0 + 0x188) & 0x3;
			u32 div = ((clk00 >> 4) & 0xff) + 1;
			u32 mhz = ((clk00 & 0x3) == 1) ? (480 / div) : (40 / div);
			const char *mode = (ctrl & BIT(8)) ? "QPI" :
					   (ctrl & BIT(24)) ? "QIO" : "SPI";

			dev_info(&pdev->dev,
				 "MSPI0 %u MHz %s (din_mode=%u din_num=%u extra_dummy=%u)\n",
				 mhz, mode, dmode, dnum, (cali >> 2) & 0x7);
		}
		if (s0)
			iounmap(s0);
		if (clk_reg)
			iounmap(clk_reg);
	}
	dev_info(&pdev->dev, "registered %llu KiB %s Flash MTD\n",
		 (unsigned long long)(flash->mtd.size / SZ_1K),
		 read_only ? "read-only" : "writable");
	return 0;
}

static void esp32p4_flash_remove(struct platform_device *pdev)
{
	struct esp32p4_flash *flash = platform_get_drvdata(pdev);

	mtd_device_unregister(&flash->mtd);
}

static const struct of_device_id esp32p4_flash_of_match[] = {
	{ .compatible = "espressif,esp32p4-flash-mtd" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32p4_flash_of_match);

static struct platform_driver esp32p4_flash_driver = {
	.probe = esp32p4_flash_probe,
	.remove = esp32p4_flash_remove,
	.driver = {
		.name = "esp32p4-flash-mtd",
		.of_match_table = esp32p4_flash_of_match,
	},
};
module_platform_driver(esp32p4_flash_driver);

MODULE_DESCRIPTION("ESP32-P4 bootloader-mapped Flash MTD driver");
MODULE_LICENSE("GPL");
