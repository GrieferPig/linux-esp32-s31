// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unified MTD NOR flash driver for Espressif ESP32-P4 and ESP32-S31.
 *
 * Exposes the bootloader-mapped 16 MiB lower XIP window directly and routes
 * writes, erases, and reads above the XIP window through a SoC-specific
 * safe-execution backend (retained SRAM worker on P4, OpenSBI ROM proxy on S31).
 */

#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/io.h>
#include <linux/irqflags.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mtd/mtd.h>
#include <linux/mtd/partitions.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/smp.h>

#if IS_ENABLED(CONFIG_MTD_ESP32P4_FLASH)
#include <linux/soc/espressif/esp32p4.h>
#endif
#if IS_ENABLED(CONFIG_MTD_ESP32S31_FLASH)
#include <asm/sbi.h>
#include <linux/soc/espressif/esp32s31-cache.h>
#endif

#define ESP32_FLASH_XIP_BASE		0x40000000U
#define ESP32_FLASH_XIP_SIZE		0x01000000U
#define ESP32_FLASH_FIFO_BYTES		64U

struct espressif_flash;

struct espressif_flash_ops {
	int (*probe_id)(struct platform_device *pdev, struct espressif_flash *flash,
			bool *backend_ready, u32 *physical_size, u32 *mapped_size,
			u32 *total_size, bool *read_only);
	int (*read_raw)(struct espressif_flash *flash, u32 from, u8 *buf, u32 len);
	int (*write)(struct espressif_flash *flash, loff_t to, size_t len,
		     size_t *retlen, const u_char *buf);
	int (*erase)(struct espressif_flash *flash, struct erase_info *instr);
	int (*point)(struct mtd_info *mtd, loff_t from, size_t len,
		     size_t *retlen, void **virt, resource_size_t *phys);
	int (*unpoint)(struct mtd_info *mtd, loff_t from, size_t len);
	void (*post_register)(struct platform_device *pdev);
};

struct espressif_flash {
	void __iomem *base;
	phys_addr_t phys_base;
	struct mtd_info mtd;
	struct mutex lock;
	u32 mapped_size;
	const struct espressif_flash_ops *ops;
};

/*
 * The ROM reports the 0x9f bytes as manufacturer, type, density (MSB first).
 * Accept conventional exponential densities through 256 Mbit.
 */
static u32 esp32_flash_jedec_size(u32 id)
{
	u8 manufacturer = id >> 16;
	u8 type = id >> 8;
	u8 density = id;

	if (id >> 24 || !manufacturer || manufacturer == 0xff ||
	    !type || type == 0xff || density < 0x14 || density > 0x19)
		return 0;

	return 1U << density;
}

#if IS_ENABLED(CONFIG_MTD_ESP32P4_FLASH)
#define P4_EFUSE_RD_REPEAT_DATA1	0x5012d034U
#define P4_EFUSE_RD_REPEAT_ERR1		0x5012d180U
#define P4_EFUSE_CRYPT_COUNT		GENMASK(20, 18)
#define P4_L2_CACHE_CTRL		0x3ff10270U
#define P4_L2_SHUT_DMA			BIT(4)
#define P4_SPI1_DDR_CTRL		0x5008d0d4U
#define P4_SPI1_DDR_EN			BIT(0)
#define P4_NOR_GD25Q128			0xc84018U
#define P4_NOR_GD25Q256			0xc84019U

/* On-chip SRAM not used by either revision's 256 KiB L2 allocation. */
#define P4_RAM_START			0x4ff7d000u
#define P4_RAM_BUS			0x8ff7d000u
#define P4_RAM_SIZE			0x3000u
#define P4_RAM_PARK_OFFSET		0x30u
#define P4_RAM_CALL_OFFSET		0x1000u
#define P4_RAM_STACK(cpu)		(P4_RAM_BUS + ((cpu) ? 0x3000u : 0x2000u))

struct p4_ram_call {
	u32 entered, release, exited;
	u32 opcode, address, length;
	u8 data[ESP32_FLASH_FIFO_BYTES];
};

extern char p4_ram_blob_start[], p4_ram_blob_end[];
asm(".pushsection .rodata.p4_nor_sram, \"a\"\n"
    ".global p4_ram_blob_start, p4_ram_blob_end\n"
    "p4_ram_blob_start:\n"
    ".incbin \"drivers/mtd/devices/p4-ram-worker.bin\"\n"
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
	/* Raw SPI does not implement inline decryption; disallow DDR/L2 DMA. */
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
	if (op != 0x13 && op != 0x9f && addr < SZ_16M) {
		int cache_ret = esp32p4_flash_cache_invalidate(ESP32_FLASH_XIP_BASE + addr,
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

static int esp32p4_flash_probe_id(struct platform_device *pdev,
				  struct espressif_flash *flash,
				  bool *backend_ready, u32 *physical_size,
				  u32 *mapped_size, u32 *total_size,
				  bool *read_only)
{
	u32 device_id;
	u8 rdid[4];
	bool use_worker;
	int ret;

	*backend_ready = p4_ram_prepare(&pdev->dev);

	/* Prefer SPL's /chosen property; fall back to SRAM RDID for older U-Boot. */
	ret = of_property_read_u32(of_chosen, "espressif,flash-jedec-id", &device_id);
	if (ret) {
		if (!*backend_ready)
			return dev_err_probe(&pdev->dev, ret, "missing SPL JEDEC ID\n");
		ret = p4_ram_access(0x9f, 0, rdid, sizeof(rdid));
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "failed to read NOR JEDEC ID\n");
		device_id = ((u32)rdid[0] << 16) | ((u32)rdid[1] << 8) | rdid[2];
	}
	*physical_size = esp32_flash_jedec_size(device_id);
	if (!*physical_size)
		return dev_err_probe(&pdev->dev, -ENODEV, "unsupported JEDEC ID %#x\n",
				     device_id);
	*mapped_size = min_t(u32, *physical_size, ESP32_FLASH_XIP_SIZE);
	dev_info(&pdev->dev, "JEDEC %06x: %u KiB physical, %u KiB XIP-accessible\n",
		 device_id, *physical_size / SZ_1K, *mapped_size / SZ_1K);

	use_worker = *backend_ready &&
		     (device_id == P4_NOR_GD25Q128 || device_id == P4_NOR_GD25Q256);
	if (!use_worker && !*read_only) {
		dev_warn(&pdev->dev, "raw SPI1 unavailable; keeping the mapped NOR read-only\n");
		*read_only = true;
	}
	*total_size = use_worker && device_id == P4_NOR_GD25Q256 ?
		      *physical_size : *mapped_size;
	return 0;
}

static int esp32p4_flash_read_raw(struct espressif_flash *flash, u32 from,
				  u8 *buf, u32 len)
{
	return p4_ram_access(0x13, from, buf, len);
}

static int esp32p4_flash_write_impl(struct espressif_flash *flash, loff_t to,
				    size_t len, size_t *retlen, const u_char *buf)
{
	int ret = 0;

	while (len) {
		u32 bytes = min_t(size_t, len, ESP32_FLASH_FIFO_BYTES);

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
	return ret;
}

static int esp32p4_flash_erase_impl(struct espressif_flash *flash,
				    struct erase_info *instr)
{
	u64 offset = instr->addr, len = instr->len;
	int ret = 0;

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
	return ret;
}

static int esp32p4_flash_point(struct mtd_info *mtd, loff_t from, size_t len,
			       size_t *retlen, void **virt,
			       resource_size_t *phys)
{
	struct espressif_flash *flash = container_of(mtd, struct espressif_flash, mtd);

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

static void esp32p4_flash_post_register(struct platform_device *pdev)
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

static const struct espressif_flash_ops esp32p4_flash_ops = {
	.probe_id = esp32p4_flash_probe_id,
	.read_raw = esp32p4_flash_read_raw,
	.write = esp32p4_flash_write_impl,
	.erase = esp32p4_flash_erase_impl,
	.point = esp32p4_flash_point,
	.unpoint = esp32p4_flash_unpoint,
	.post_register = esp32p4_flash_post_register,
};
#endif

#if IS_ENABLED(CONFIG_MTD_ESP32S31_FLASH)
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
#define ESP32S31_FLASH_PARK_TIMEOUT_NS	(100ULL * NSEC_PER_MSEC)

extern void esp32s31_irq_poll(void);

static void esp32s31_flash_park_peer(void *unused)
{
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

static int esp32s31_flash_probe_id(struct platform_device *pdev,
				   struct espressif_flash *flash,
				   bool *backend_ready, u32 *physical_size,
				   u32 *mapped_size, u32 *total_size,
				   bool *read_only)
{
	struct sbiret id, access;

	*backend_ready = true;
	id = sbi_ecall(ESP32S31_SBI_EXT_FLASH,
		       ESP32S31_SBI_FLASH_GET_JEDEC_ID, 0, 0, 0, 0, 0, 0);
	if (id.error == SBI_ERR_NOT_SUPPORTED || id.error == SBI_ERR_INVALID_PARAM) {
		*physical_size = ESP32_FLASH_XIP_SIZE;
		*mapped_size = ESP32_FLASH_XIP_SIZE;
		dev_info(&pdev->dev,
			 "OpenSBI JEDEC query unsupported (%ld); using %u KiB XIP window\n",
			 id.error, *mapped_size / SZ_1K);
	} else if (id.error) {
		return dev_err_probe(&pdev->dev, sbi_err_map_linux_errno(id.error),
				     "OpenSBI JEDEC query failed\n");
	} else {
		*physical_size = esp32_flash_jedec_size(id.value);
		if (!*physical_size)
			return dev_err_probe(&pdev->dev, -ENODEV, "unsupported JEDEC ID %#lx\n",
					     id.value);
		*mapped_size = min_t(u32, *physical_size, ESP32_FLASH_XIP_SIZE);
		dev_info(&pdev->dev, "JEDEC %06lx: %u KiB physical, %u KiB XIP-accessible\n",
			 id.value, *physical_size / SZ_1K, *mapped_size / SZ_1K);
	}

	*total_size = *mapped_size;
	if (*physical_size > *mapped_size) {
		access = sbi_ecall(ESP32S31_SBI_EXT_FLASH,
				   ESP32S31_SBI_FLASH_GET_4B_SIZE, 0, 0, 0, 0, 0, 0);
		if (access.error)
			return dev_err_probe(&pdev->dev,
					     sbi_err_map_linux_errno(access.error),
					     "OpenSBI four-byte capability query failed\n");
		if (access.value == *physical_size)
			*total_size = *physical_size;
	}
	return 0;
}

static int esp32s31_flash_read_raw(struct espressif_flash *flash, u32 from,
				   u8 *buf, u32 len)
{
	return esp32s31_flash_rom_result("read4",
		esp32s31_flash_ecall(ESP32S31_SBI_FLASH_READ4, from, buf, len));
}

static int esp32s31_flash_write_impl(struct espressif_flash *flash, loff_t to,
				     size_t len, size_t *retlen, const u_char *buf)
{
	u8 *write_buf;
	int ret = 0;

	write_buf = kmalloc(ESP32_FLASH_FIFO_BYTES, GFP_KERNEL);
	if (!write_buf)
		return -ENOMEM;

	while (len) {
		u32 bytes;

		if (to >= flash->mapped_size) {
			bytes = min_t(size_t, len, ESP32_FLASH_FIFO_BYTES);
			bytes = min_t(u32, bytes, 256 - (to & 255));
			memcpy(write_buf, buf, bytes);
			ret = esp32s31_flash_rom_result("write4",
				esp32s31_flash_ecall(ESP32S31_SBI_FLASH_WRITE4,
						     to, write_buf, bytes));
		} else {
			u32 aligned_to = round_down((u32)to, 4);
			u32 head = (u32)to - aligned_to;
			u32 write_len;

			bytes = min_t(size_t, len, ESP32S31_FLASH_WRITE_SIZE - head);
			bytes = min_t(u32, bytes, flash->mapped_size - to);
			write_len = round_up(head + bytes, 4);

			memcpy_fromio(write_buf, flash->base + aligned_to, write_len);
			memcpy(write_buf + head, buf, bytes);
			ret = esp32s31_flash_rom_result("write",
				esp32s31_flash_ecall(ESP32S31_SBI_FLASH_WRITE,
						     aligned_to, write_buf, write_len));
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
	kfree(write_buf);
	return ret;
}

static int esp32s31_flash_erase_impl(struct espressif_flash *flash,
				     struct erase_info *instr)
{
	u64 offset = instr->addr, len = instr->len;
	struct mtd_info *mtd = &flash->mtd;
	int ret = 0;

	while (len) {
		if (offset >= flash->mapped_size) {
			u32 sector;

			for (sector = 0; sector < mtd->erasesize; sector += SZ_4K) {
				ret = esp32s31_flash_rom_result("erase4",
					esp32s31_flash_ecall(ESP32S31_SBI_FLASH_ERASE4,
							     offset + sector, NULL, SZ_4K));
				if (ret) {
					instr->fail_addr = offset + sector;
					break;
				}
			}
		} else {
			ret = esp32s31_flash_rom_result("erase",
				esp32s31_flash_ecall(ESP32S31_SBI_FLASH_ERASE,
						     offset, NULL, mtd->erasesize));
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
	return ret;
}

static const struct espressif_flash_ops esp32s31_flash_ops = {
	.probe_id = esp32s31_flash_probe_id,
	.read_raw = esp32s31_flash_read_raw,
	.write = esp32s31_flash_write_impl,
	.erase = esp32s31_flash_erase_impl,
};
#endif

static int espressif_flash_read(struct mtd_info *mtd, loff_t from, size_t len,
				size_t *retlen, u_char *buf)
{
	struct espressif_flash *flash = container_of(mtd, struct espressif_flash, mtd);
	u8 *bounce = NULL;
	size_t bytes;
	int ret = 0;

	if (from < 0 || from > mtd->size || len > mtd->size - from)
		return -EINVAL;
	if (from + len > flash->mapped_size) {
		bounce = kmalloc(ESP32_FLASH_FIFO_BYTES, GFP_KERNEL);
		if (!bounce)
			return -ENOMEM;
	}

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
		bytes = min_t(size_t, len, ESP32_FLASH_FIFO_BYTES);
		ret = flash->ops->read_raw(flash, from, bounce, bytes);
		if (ret)
			break;
		memcpy(buf, bounce, bytes);
		from += bytes;
		buf += bytes;
		len -= bytes;
		*retlen += bytes;
		cond_resched();
	}
	mutex_unlock(&flash->lock);
	kfree(bounce);
	return ret;
}

static int espressif_flash_write(struct mtd_info *mtd, loff_t to, size_t len,
				 size_t *retlen, const u_char *buf)
{
	struct espressif_flash *flash = container_of(mtd, struct espressif_flash, mtd);
	int ret;

	if (to < 0 || to >= mtd->size || len > mtd->size - to)
		return -EINVAL;

	mutex_lock(&flash->lock);
	ret = flash->ops->write(flash, to, len, retlen, buf);
	mutex_unlock(&flash->lock);
	return ret;
}

static int espressif_flash_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	struct espressif_flash *flash = container_of(mtd, struct espressif_flash, mtd);
	u64 offset = instr->addr, len = instr->len;
	int ret;

	if (!len || offset >= mtd->size || len > mtd->size - offset ||
	    (offset & (mtd->erasesize - 1)) || (len & (mtd->erasesize - 1)))
		return -EINVAL;

	mutex_lock(&flash->lock);
	ret = flash->ops->erase(flash, instr);
	mutex_unlock(&flash->lock);
	return ret;
}

static int espressif_flash_probe(struct platform_device *pdev)
{
	const struct espressif_flash_ops *ops = of_device_get_match_data(&pdev->dev);
	bool backend_ready = false,
	     read_only = of_property_read_bool(pdev->dev.of_node, "read-only");
	u32 physical_size = 0, mapped_size = 0, total_size = 0;
	struct espressif_flash *flash;
	struct resource *res;
	struct clk *clk;
	int ret;

	if (!ops)
		return -ENODEV;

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
	if (res->start != ESP32_FLASH_XIP_BASE ||
	    resource_size(res) != ESP32_FLASH_XIP_SIZE)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "Flash MMU resource must be 0x%08x..0x%08x\n",
				     ESP32_FLASH_XIP_BASE,
				     ESP32_FLASH_XIP_BASE + ESP32_FLASH_XIP_SIZE);

	flash->ops = ops;
	ret = ops->probe_id(pdev, flash, &backend_ready, &physical_size,
			    &mapped_size, &total_size, &read_only);
	if (ret)
		return ret;

	flash->base = devm_ioremap(&pdev->dev, res->start, mapped_size);
	if (!flash->base)
		return -ENOMEM;
	flash->phys_base = res->start;
	flash->mapped_size = mapped_size;

	flash->mtd.type = MTD_NORFLASH;
	flash->mtd.flags = MTD_CAP_NORFLASH;
	if (read_only)
		flash->mtd.flags = (flash->mtd.flags & ~MTD_WRITEABLE) | MTD_NO_ERASE;
	flash->mtd.size = total_size;
	flash->mtd.erasesize = SZ_4K;
	flash->mtd.writesize = 1;
	flash->mtd.writebufsize = 1;
	flash->mtd._read = espressif_flash_read;
	flash->mtd._point = ops->point;
	flash->mtd._unpoint = ops->unpoint;
	if (!read_only) {
		flash->mtd._write = espressif_flash_write;
		flash->mtd._erase = espressif_flash_erase;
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
	if (ops->post_register)
		ops->post_register(pdev);
	dev_info(&pdev->dev, "registered %llu KiB %s Flash MTD\n",
		 (unsigned long long)(flash->mtd.size / SZ_1K),
		 read_only ? "read-only" : "writable");
	return 0;
}

static void espressif_flash_remove(struct platform_device *pdev)
{
	struct espressif_flash *flash = platform_get_drvdata(pdev);

	mtd_device_unregister(&flash->mtd);
}

static const struct of_device_id espressif_flash_of_match[] = {
#if IS_ENABLED(CONFIG_MTD_ESP32P4_FLASH)
	{ .compatible = "espressif,esp32p4-flash-mtd", .data = &esp32p4_flash_ops },
#endif
#if IS_ENABLED(CONFIG_MTD_ESP32S31_FLASH)
	{ .compatible = "espressif,esp32s31-flash-mtd", .data = &esp32s31_flash_ops },
#endif
	{ }
};
MODULE_DEVICE_TABLE(of, espressif_flash_of_match);

static struct platform_driver espressif_flash_driver = {
	.probe = espressif_flash_probe,
	.remove = espressif_flash_remove,
	.driver = {
		.name = "espressif-flash-mtd",
		.of_match_table = espressif_flash_of_match,
	},
};
module_platform_driver(espressif_flash_driver);

MODULE_DESCRIPTION("Espressif ESP32-P4/ESP32-S31 bootloader-mapped Flash MTD driver");
MODULE_LICENSE("GPL");
