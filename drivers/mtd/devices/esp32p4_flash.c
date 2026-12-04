// SPDX-License-Identifier: GPL-2.0-only
/*
 * MTD access to the ESP32-P4 bootloader-provided Flash MMU window.
 *
 * TRM ch.9 System and Memory / ch.47 SPI Controller: MSPI0 maps SPI NOR flash
 * into 0x40000000..0x41000000, while SPI1 issues program/erase commands.
 * While SPI1 accesses flash, both harts execute strictly from PSRAM/ROM with
 * IRQs disabled so no flash XIP instruction fetch or data read reaches MSPI0.
 */

#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/io.h>
#include <linux/irqflags.h>
#include <linux/module.h>
#include <linux/mtd/mtd.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/soc/espressif/esp32p4.h>

/* P4 rev1.3 mask ROM SPI flash entry points (esp32p4.rom.ld). */
#define ESP32P4_ROM_SPIFLASH_ERASE_SECTOR	0x4fc0014cU
#define ESP32P4_ROM_SPIFLASH_WRITE		0x4fc00154U
#define ESP32P4_ROM_SPIFLASH_UNLOCK		0x4fc0015cU
#define ESP32P4_ROM_SPIFLASH_CONFIG_PARAM	0x4fc00168U
#define ESP32P4_ROM_SPIFLASH_LEGACY_DATA	0x4ffbffe8U

#define ESP32P4_FLASH_XIP_BASE			0x40000000U
#define ESP32P4_FLASH_XIP_SIZE			0x01000000U
#define ESP32P4_FLASH_BLOCK_SIZE		SZ_64K
#define ESP32P4_FLASH_SECTOR_SIZE		SZ_4K
#define ESP32P4_FLASH_PAGE_SIZE			256U
#define ESP32P4_FLASH_STATUS_MASK		0xffffU
#define ESP32P4_FLASH_WRITE_SIZE		32

/* Matches esp_rom_spiflash_chip_t in IDF esp_rom_spiflash.h (head of rom_spiflash_legacy_data). */
struct esp32p4_rom_flashchip {
	u32 device_id;
	u32 chip_size;
	u32 block_size;
	u32 sector_size;
	u32 page_size;
	u32 status_mask;
};

struct esp32p4_flash {
	void __iomem *base;
	phys_addr_t phys_base;
	struct mtd_info mtd;
	struct mutex lock;
};

/*
 * Park and ROM-call trampolines live in .data (PSRAM) so neither CPU fetches
 * from Flash XIP while SPI1 is programming or erasing.
 */
static volatile u32 p4_park_state[2];

extern void esp32p4_flash_park_ram(volatile u32 *state);
extern int esp32p4_flash_rom_call_ram(u32 fn, u32 a0, u32 a1, u32 a2,
				      u32 a3, u32 a4, u32 a5);
extern char esp32p4_flash_ram_end[];

asm(
".pushsection .data..p4_flash_ram, \"awx\", @progbits\n"
".balign 4\n"
"esp32p4_flash_park_ram:\n"
"	li	t0, 1\n"
"	fence	iorw, iorw\n"
"	sw	t0, 0(a0)\n"
"	fence	iorw, iorw\n"
"1:\n"
"	lw	t1, 4(a0)\n"
"	beqz	t1, 1b\n"
"	fence	iorw, iorw\n"
"	ret\n"
"\n"
"esp32p4_flash_rom_call_ram:\n"
"	addi	sp, sp, -16\n"
"	sw	ra, 12(sp)\n"
"	mv	t0, a0\n"
"	mv	a0, a1\n"
"	mv	a1, a2\n"
"	mv	a2, a3\n"
"	mv	a3, a4\n"
"	mv	a4, a5\n"
"	mv	a5, a6\n"
"	jalr	t0\n"
"	lw	ra, 12(sp)\n"
"	addi	sp, sp, 16\n"
"	ret\n"
"esp32p4_flash_ram_end:\n"
".popsection\n"
);

static void esp32p4_flash_park_peer(void *unused)
{
	esp32p4_flash_park_ram(p4_park_state);
}

static int esp32p4_flash_rom_op6(u32 fn, u32 a0, u32 a1, u32 a2,
				   u32 a3, u32 a4, u32 a5)
{
	unsigned long flags;
	int cpu, peer, err = 0;
	bool parked = false;
	int ret;

	cpus_read_lock();
	cpu = get_cpu();
	peer = cpu ^ 1;

	if (peer < nr_cpu_ids && cpu_online(peer)) {
		WRITE_ONCE(p4_park_state[0], 0);
		WRITE_ONCE(p4_park_state[1], 0);
		smp_mb();
		err = smp_call_function_single(peer, esp32p4_flash_park_peer,
					       NULL, false);
		if (err) {
			put_cpu();
			cpus_read_unlock();
			return err;
		}
		while (!READ_ONCE(p4_park_state[0]))
			cpu_relax();
		parked = true;
	}

	local_irq_save(flags);
	ret = esp32p4_flash_rom_call_ram(fn, a0, a1, a2, a3, a4, a5);
	local_irq_restore(flags);

	if (parked) {
		smp_mb();
		WRITE_ONCE(p4_park_state[1], 1);
	}

	put_cpu();
	cpus_read_unlock();
	if (ret) {
		pr_err_ratelimited("esp32p4-flash: ROM fn %#x(%#x, %#x, %#x) failed: %d\n",
				   fn, a0, a1, a2, ret);
		return ret == 2 ? -ETIMEDOUT : -EIO;
	}
	return 0;
}

static int esp32p4_flash_rom_op(u32 fn, u32 a0, u32 a1, u32 a2)
{
	return esp32p4_flash_rom_op6(fn, a0, a1, a2, 0, 0, 0);
}

static int esp32p4_flash_read(struct mtd_info *mtd, loff_t from, size_t len,
			      size_t *retlen, u_char *buf)
{
	struct esp32p4_flash *flash = container_of(mtd, struct esp32p4_flash, mtd);

	if (from < 0 || from >= mtd->size || len > mtd->size - from)
		return -EINVAL;

	mutex_lock(&flash->lock);
	memcpy_fromio(buf, flash->base + from, len);
	mutex_unlock(&flash->lock);
	*retlen = len;
	return 0;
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

	if (from < 0 || from >= mtd->size || len > mtd->size - from)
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
	u8 *write_buf;
	int ret = 0;

	if (to < 0 || to >= mtd->size || len > mtd->size - to)
		return -EINVAL;

	write_buf = kmalloc(ESP32P4_FLASH_WRITE_SIZE + 3, GFP_KERNEL);
	if (!write_buf)
		return -ENOMEM;

	mutex_lock(&flash->lock);
	while (len) {
		u32 aligned_to = round_down((u32)to, 4);
		u32 head = (u32)to - aligned_to;
		u32 bytes = min_t(size_t, len, ESP32P4_FLASH_WRITE_SIZE - head);
		u32 write_len = round_up(head + bytes, 4);

		memcpy_fromio(write_buf, flash->base + aligned_to, write_len);
		memcpy(write_buf + head, buf, bytes);

		ret = esp32p4_flash_rom_op(ESP32P4_ROM_SPIFLASH_WRITE,
					   aligned_to, (u32)(unsigned long)write_buf,
					   write_len);
		if (ret)
			break;
		ret = esp32p4_flash_cache_invalidate(flash->phys_base + aligned_to,
						   write_len);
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

static int esp32p4_flash_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	struct esp32p4_flash *flash = container_of(mtd, struct esp32p4_flash, mtd);
	u64 offset = instr->addr, len = instr->len;
	int ret = 0;

	if (!len || (offset & (mtd->erasesize - 1)) || (len & (mtd->erasesize - 1)))
		return -EINVAL;

	mutex_lock(&flash->lock);
	while (len) {
		u32 s, sectors = mtd->erasesize / ESP32P4_FLASH_SECTOR_SIZE;
		u32 first_sector = (u32)offset / ESP32P4_FLASH_SECTOR_SIZE;

		for (s = 0; s < sectors; s++) {
			ret = esp32p4_flash_rom_op(ESP32P4_ROM_SPIFLASH_ERASE_SECTOR,
						   first_sector + s, 0, 0);
			if (ret) {
				instr->fail_addr = offset;
				goto out;
			}
		}
		ret = esp32p4_flash_cache_invalidate(flash->phys_base + offset,
						   mtd->erasesize);
		if (ret) {
			instr->fail_addr = offset;
			break;
		}
		offset += mtd->erasesize;
		len -= mtd->erasesize;
		cond_resched();
	}
out:
	mutex_unlock(&flash->lock);
	return ret;
}

static int esp32p4_flash_probe(struct platform_device *pdev)
{
	struct esp32p4_rom_flashchip *chip;
	struct esp32p4_flash *flash;
	struct resource *res;
	struct clk *clk;
	bool read_only = of_property_read_bool(pdev->dev.of_node, "read-only");
	u32 device_id = 0;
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

	if (read_only)
		goto map_flash;

	esp32p4_cache_sync_for_exec((unsigned long)esp32p4_flash_park_ram,
				    (unsigned long)esp32p4_flash_ram_end);

	/*
	 * IDF bootloader_flash_config_esp32p4.c update_flash_config() refreshes
	 * rom_spiflash_legacy_data->chip via esp_rom_spiflash_config_param().
	 * Without it, the mask ROM defaults chip_size below 16 MiB and rejects
	 * erase/write at high offsets such as /persist (0xe80000..0x1000000).
	 */
	chip = *(struct esp32p4_rom_flashchip * volatile *)(unsigned long)ESP32P4_ROM_SPIFLASH_LEGACY_DATA;
	if (chip) {
		device_id = chip->device_id;
		dev_info(&pdev->dev,
			 "ROM flashchip pre-config: id=%#08x size=%#x\n",
			 chip->device_id, chip->chip_size);
	} else {
		dev_warn(&pdev->dev, "ROM flashchip legacy pointer is NULL\n");
	}

	ret = esp32p4_flash_rom_op6(ESP32P4_ROM_SPIFLASH_CONFIG_PARAM,
				    device_id, ESP32P4_FLASH_XIP_SIZE,
				    ESP32P4_FLASH_BLOCK_SIZE,
				    ESP32P4_FLASH_SECTOR_SIZE,
				    ESP32P4_FLASH_PAGE_SIZE,
				    ESP32P4_FLASH_STATUS_MASK);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to configure ROM flash parameters\n");

	ret = esp32p4_flash_rom_op(ESP32P4_ROM_SPIFLASH_UNLOCK, 0, 0, 0);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "failed to unlock SPI flash\n");

map_flash:
	/* Kernel XIP text resides inside 0x40000000..0x41000000 in iomem_resource. */
	flash->base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!flash->base)
		return -ENOMEM;
	flash->phys_base = res->start;

	flash->mtd.type = MTD_NORFLASH;
	flash->mtd.flags = MTD_CAP_NORFLASH;
	if (read_only)
		flash->mtd.flags = (flash->mtd.flags & ~MTD_WRITEABLE) | MTD_NO_ERASE;
	flash->mtd.size = resource_size(res);
	/* JFFS2 requires an 8 KiB minimum erase block on this NOR. */
	flash->mtd.erasesize = SZ_8K;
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
	dev_info(&pdev->dev, "registered %llu KiB %s XIP Flash MTD window\n",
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
