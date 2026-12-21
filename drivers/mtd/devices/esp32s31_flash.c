// SPDX-License-Identifier: GPL-2.0-only
/*
 * MTD access to the ESP32-S31 bootloader-provided Flash MMU window.
 *
 * Write and erase use an OpenSBI M-mode proxy for the ROM APIs.  The proxy
 * parks the peer hart, runs the ROM operation from SRAM with auto-suspend
 * disabled, then restores normal XIP operation before returning to Linux.
 */

#include <linux/io.h>
#include <linux/irqflags.h>
#include <linux/ktime.h>
#include <linux/cpu.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/mtd/mtd.h>
#include <linux/mtd/partitions.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/smp.h>

#include <asm/sbi.h>

#include <linux/soc/espressif/esp32s31-cache.h>

#include "esp32_flash_geometry.h"

#define ESP32S31_FLASH_WRITE_SIZE	32
#define ESP32S31_SBI_EXT_FLASH		0x09000000
#define ESP32S31_SBI_FLASH_WRITE	0
#define ESP32S31_SBI_FLASH_ERASE	1
#define ESP32S31_SBI_FLASH_PREPARE	2
#define ESP32S31_SBI_FLASH_PARK		3
#define ESP32S31_SBI_FLASH_PARK_STATUS	4
#define ESP32S31_SBI_FLASH_RELEASE	5
#define ESP32S31_SBI_FLASH_GET_JEDEC_ID	6
#define ESP32S31_SBI_FLASH_GET_4B_SIZE	7
#define ESP32S31_SBI_FLASH_READ4	8
#define ESP32S31_SBI_FLASH_WRITE4	9
#define ESP32S31_SBI_FLASH_ERASE4	10
#define ESP32S31_FLASH_FIFO_BYTES	64
#define ESP32S31_FLASH_PARK_TIMEOUT_NS	(100ULL * NSEC_PER_MSEC)
/* SPL maps the complete flash linearly, without a raw-offset bias. */
#define ESP32S31_FLASH_XIP_BASE		0x40000000
#define ESP32S31_FLASH_XIP_SIZE		0x01000000
#define ESP32S31_FLASH_RAW_OFFSET	0x00000000

struct esp32s31_flash {
	void __iomem *base;
	phys_addr_t phys_base;
	struct mtd_info mtd;
	u32 raw_offset;
	u32 mapped_size;
	struct mutex lock;
};

/* Use the same IRQ delivery fallback as the S31 idle path, only while the
 * caller has IRQs enabled. Never dispatch callbacks from the parked IRQ or
 * an IRQ-disabled raw-lock wait.
 */
extern void esp32s31_irq_poll(void);

static void esp32s31_flash_park_peer(void *unused)
{
	/* Both polling code and handshake words live in OpenSBI SRAM. */
	sbi_ecall(ESP32S31_SBI_EXT_FLASH, ESP32S31_SBI_FLASH_PARK,
		  0, 0, 0, 0, 0, 0);
}

static struct sbiret esp32s31_flash_ecall(unsigned long funcid, u32 address,
					  void *buffer, u32 length)
{
	struct sbiret ret, release;
	int cpu, peer, error;
	bool queued = false;
	u64 deadline;

	cpus_read_lock();
	cpu = get_cpu();
	peer = cpu ^ 1;
	if (peer >= nr_cpu_ids || !cpu_online(peer)) {
		ret = (struct sbiret){ .error = -1, .value = 1 };
		goto out;
	}
	ret = sbi_ecall(ESP32S31_SBI_EXT_FLASH, ESP32S31_SBI_FLASH_PREPARE,
			peer, 0, 0, 0, 0, 0);
	if (ret.error || ret.value)
		goto out;
	error = smp_call_function_single(peer, esp32s31_flash_park_peer,
					 NULL, false);
	if (error) {
		ret = (struct sbiret){ .error = -1, .value = 1 };
		goto release_peer;
	}
	queued = true;
	deadline = ktime_get_mono_fast_ns() + ESP32S31_FLASH_PARK_TIMEOUT_NS;
	for (;;) {
		ret = sbi_ecall(ESP32S31_SBI_EXT_FLASH,
				ESP32S31_SBI_FLASH_PARK_STATUS,
				peer, 0, 0, 0, 0, 0);
		if (ret.error)
			goto release_peer;
		if (ret.value & 1)
			break;
		if (ktime_get_mono_fast_ns() >= deadline) {
			ret = (struct sbiret){ .error = -1, .value = 2 };
			goto release_peer;
		}
		/* A remote TLB caller can be waiting for this CPU while it is
		 * arranging the park. Service incoming IRQs through their normal
		 * handlers if CLIC's sentinel has delayed hardware entry.
		 */
		if (!irqs_disabled())
			esp32s31_irq_poll();
		cpu_relax();
	}
	ret = sbi_ecall(ESP32S31_SBI_EXT_FLASH, funcid, address,
			buffer ? virt_to_phys((void *)buffer) : 0, length,
			0, 0, 0);
release_peer:
	release = sbi_ecall(ESP32S31_SBI_EXT_FLASH, ESP32S31_SBI_FLASH_RELEASE,
			    peer, queued, 0, 0, 0, 0);
	if (!ret.error && !ret.value && (release.error || release.value))
		ret = release;
out:
	put_cpu();
	cpus_read_unlock();
	return ret;
}

static int esp32s31_flash_rom_result(const char *operation, struct sbiret ret)
{
	int result = ret.error ? ret.value ?: 1 : ret.value;

	if (!result)
		return 0;
	pr_err("esp32s31-flash: %s failed: SBI error %ld, result %#x\n",
	       operation, ret.error, result);
	return result == 2 ? -ETIMEDOUT : -EIO;
}

static int esp32s31_flash_read(struct mtd_info *mtd, loff_t from,
			       size_t len, size_t *retlen, u_char *buf)
{
	struct esp32s31_flash *flash = container_of(mtd, struct esp32s31_flash, mtd);
	u8 *bounce = NULL;
	size_t bytes;
	int ret = 0;

	if (from < 0 || from > mtd->size || len > mtd->size - from)
		return -EINVAL;
	if (from + len > flash->mapped_size) {
		bounce = kmalloc(ESP32S31_FLASH_FIFO_BYTES, GFP_KERNEL);
		if (!bounce)
			return -ENOMEM;
	}

	mutex_lock(&flash->lock);
	if (from < flash->mapped_size) {
		bytes = min_t(size_t, len, flash->mapped_size - from);
		memcpy_fromio(buf, flash->base + from, bytes);
		from += bytes;
		len -= bytes;
		buf += bytes;
		*retlen += bytes;
	}
	while (len) {
		bytes = min_t(size_t, len, ESP32S31_FLASH_FIFO_BYTES);
		ret = esp32s31_flash_rom_result("read4",
			esp32s31_flash_ecall(ESP32S31_SBI_FLASH_READ4,
					     flash->raw_offset + from, bounce, bytes));
		if (ret)
			break;
		memcpy(buf, bounce, bytes);
		from += bytes;
		len -= bytes;
		buf += bytes;
		*retlen += bytes;
		cond_resched();
	}
	mutex_unlock(&flash->lock);
	kfree(bounce);
	return ret;
}

static int esp32s31_flash_program(u32 address, u32 *buffer, u32 length)
{
	struct sbiret ret = esp32s31_flash_ecall(ESP32S31_SBI_FLASH_WRITE,
						address, buffer, length);

	return esp32s31_flash_rom_result("write", ret);
}

static int esp32s31_flash_erase_rom(u32 address, u32 length)
{
	struct sbiret ret = esp32s31_flash_ecall(ESP32S31_SBI_FLASH_ERASE,
						address, NULL, length);

	return esp32s31_flash_rom_result("erase", ret);
}

static int esp32s31_flash_write(struct mtd_info *mtd, loff_t to, size_t len,
				 size_t *retlen, const u_char *buf)
{
	struct esp32s31_flash *flash = container_of(mtd, struct esp32s31_flash, mtd);
	u8 *write_buf;
	int ret = 0;

	if (to < 0 || to >= mtd->size || len > mtd->size - to)
		return -EINVAL;

	write_buf = kmalloc(ESP32S31_FLASH_FIFO_BYTES, GFP_KERNEL);
	if (!write_buf)
		return -ENOMEM;

	mutex_lock(&flash->lock);
	while (len) {
		u32 bytes;

		if (to >= flash->mapped_size) {
			bytes = min_t(size_t, len, ESP32S31_FLASH_FIFO_BYTES);
			bytes = min_t(u32, bytes, 256 - (to & 255));
			memcpy(write_buf, buf, bytes);
			ret = esp32s31_flash_rom_result("write4",
				esp32s31_flash_ecall(ESP32S31_SBI_FLASH_WRITE4,
					flash->raw_offset + to, write_buf, bytes));
		} else {
			u32 aligned_to = round_down((u32)to, 4);
			u32 head = (u32)to - aligned_to;
			u32 write_len;

			bytes = min_t(size_t, len, ESP32S31_FLASH_WRITE_SIZE - head);
			bytes = min_t(u32, bytes, flash->mapped_size - to);
			write_len = round_up(head + bytes, 4);

			memcpy_fromio(write_buf, flash->base + aligned_to, write_len);
			memcpy(write_buf + head, buf, bytes);
			ret = esp32s31_flash_program(flash->raw_offset + aligned_to,
					     (u32 *)write_buf, write_len);
			if (!ret)
				ret = esp32s31_cache_invalidate(flash->phys_base + aligned_to,
							       write_len);
		}
		if (ret)
			break;
		to += bytes;
		buf += bytes;
		len -= bytes;
		*retlen += bytes;
	}
	mutex_unlock(&flash->lock);
	kfree(write_buf);
	return ret;
}

static int esp32s31_flash_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	struct esp32s31_flash *flash = container_of(mtd, struct esp32s31_flash, mtd);
	u64 offset = instr->addr, len = instr->len;
	int ret = 0;

	if (!len || offset >= mtd->size || len > mtd->size - offset ||
	    offset & (mtd->erasesize - 1) || len & (mtd->erasesize - 1))
		return -EINVAL;

	mutex_lock(&flash->lock);
	while (len) {
		if (offset >= flash->mapped_size) {
			u32 sector;

			for (sector = 0; sector < mtd->erasesize; sector += SZ_4K) {
				ret = esp32s31_flash_rom_result("erase4",
					esp32s31_flash_ecall(ESP32S31_SBI_FLASH_ERASE4,
						flash->raw_offset + offset + sector,
						NULL, SZ_4K));
				if (ret) {
					instr->fail_addr = offset + sector;
					break;
				}
			}
		} else {
			ret = esp32s31_flash_erase_rom(flash->raw_offset + offset,
						       mtd->erasesize);
			if (!ret)
				ret = esp32s31_cache_invalidate(flash->phys_base + offset,
							       mtd->erasesize);
			if (ret)
				instr->fail_addr = offset;
		}
		if (ret)
			break;
		offset += mtd->erasesize;
		len -= mtd->erasesize;
		cond_resched();
	}
	mutex_unlock(&flash->lock);
	return ret;
}

static int esp32s31_flash_probe(struct platform_device *pdev)
{
	struct esp32s31_flash *flash;
	struct resource *res;
	struct sbiret id, access;
	u32 physical_size, mapped_size;
	bool read_only = of_property_read_bool(pdev->dev.of_node, "read-only");
	int ret;

	flash = devm_kzalloc(&pdev->dev, sizeof(*flash), GFP_KERNEL);
	if (!flash)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "missing Flash MMU resource\n");
	if (res->start != ESP32S31_FLASH_XIP_BASE ||
	    resource_size(res) != ESP32S31_FLASH_XIP_SIZE)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "Flash MMU resource must be 0x%08x..0x%08x\n",
				     ESP32S31_FLASH_XIP_BASE,
				     ESP32S31_FLASH_XIP_BASE + ESP32S31_FLASH_XIP_SIZE);
	id = sbi_ecall(ESP32S31_SBI_EXT_FLASH,
		       ESP32S31_SBI_FLASH_GET_JEDEC_ID, 0, 0, 0, 0, 0, 0);
	if (id.error == SBI_ERR_NOT_SUPPORTED || id.error == SBI_ERR_INVALID_PARAM) {
		physical_size = resource_size(res);
		mapped_size = resource_size(res);
		dev_info(&pdev->dev,
			 "OpenSBI JEDEC query unsupported (%ld); using %u KiB XIP window\n",
			 id.error, mapped_size / SZ_1K);
	} else if (id.error) {
		return dev_err_probe(&pdev->dev, sbi_err_map_linux_errno(id.error),
				     "OpenSBI JEDEC query failed\n");
	} else {
		physical_size = esp32_flash_jedec_size(id.value);
		if (!physical_size)
			return dev_err_probe(&pdev->dev, -ENODEV, "unsupported JEDEC ID %#lx\n",
					     id.value);
		mapped_size = min_t(u32, physical_size, resource_size(res));
		dev_info(&pdev->dev, "JEDEC %06lx: %u KiB physical, %u KiB XIP-accessible\n",
			 id.value, physical_size / SZ_1K, mapped_size / SZ_1K);
	}
	/* Flash XIP DTB may be reserved inside 0x40000000..0x41000000. */
	flash->base = devm_ioremap(&pdev->dev, res->start, mapped_size);
	if (!flash->base)
		return -ENOMEM;
	flash->phys_base = res->start;
	flash->raw_offset = ESP32S31_FLASH_RAW_OFFSET;

	flash->mtd.type = MTD_NORFLASH;
	flash->mtd.flags = MTD_CAP_NORFLASH;
	if (read_only)
		flash->mtd.flags = (flash->mtd.flags & ~MTD_WRITEABLE) | MTD_NO_ERASE;
	flash->mapped_size = mapped_size;
	flash->mtd.size = mapped_size;
	if (physical_size > mapped_size) {
		access = sbi_ecall(ESP32S31_SBI_EXT_FLASH,
				  ESP32S31_SBI_FLASH_GET_4B_SIZE, 0, 0, 0, 0, 0, 0);
		if (access.error)
			return dev_err_probe(&pdev->dev,
					     sbi_err_map_linux_errno(access.error),
					     "OpenSBI four-byte capability query failed\n");
		if (access.value == physical_size)
			flash->mtd.size = physical_size;
	}
	flash->mtd.erasesize = SZ_4K;
	flash->mtd.writesize = 1;
	flash->mtd.writebufsize = 1;
	flash->mtd._read = esp32s31_flash_read;
	if (!read_only) {
		flash->mtd._write = esp32s31_flash_write;
		flash->mtd._erase = esp32s31_flash_erase;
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
	dev_info(&pdev->dev, "registered %llu KiB %s Flash MTD\n",
		 (unsigned long long)(flash->mtd.size / SZ_1K),
		 read_only ? "read-only" : "writable");
	return 0;
}

static void esp32s31_flash_remove(struct platform_device *pdev)
{
	struct esp32s31_flash *flash = platform_get_drvdata(pdev);

	mtd_device_unregister(&flash->mtd);
}

static const struct of_device_id esp32s31_flash_of_match[] = {
	{ .compatible = "espressif,esp32s31-flash-mtd" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32s31_flash_of_match);

static struct platform_driver esp32s31_flash_driver = {
	.probe = esp32s31_flash_probe,
	.remove = esp32s31_flash_remove,
	.driver = {
		.name = "esp32s31-flash-mtd",
		.of_match_table = esp32s31_flash_of_match,
	},
};
module_platform_driver(esp32s31_flash_driver);

MODULE_DESCRIPTION("ESP32-S31 bootloader-mapped Flash MTD driver");
MODULE_LICENSE("GPL");
