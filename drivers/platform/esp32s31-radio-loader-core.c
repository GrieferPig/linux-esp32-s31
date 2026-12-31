// SPDX-License-Identifier: GPL-2.0-only
/* Fixed flash-XIP, instruction-SRAM alias and writable kernel arena. */
#include <linux/module.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>
#ifdef CONFIG_ESP32S31_RADIO_XIP
#include <linux/bitmap.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioremap.h>
#include <linux/mutex.h>
#include <linux/string.h>
#include <asm/cacheflush.h>
#include <asm/tlbflush.h>
#include <asm/set_memory.h>
#include "esp32s31-radio-xip.h"

u8 esp32s31_radio_xip_ram[S31_XIP_RAM_SIZE] __aligned(PAGE_SIZE);
EXPORT_SYMBOL_GPL(esp32s31_radio_xip_ram);
static void *esp32s31_radio_wifi_iram_mapping;

static DEFINE_MUTEX(s31_xip_mappings_lock);
static DECLARE_BITMAP(s31_xip_mappings, S31_XIP_MAP_SIZE / PAGE_SIZE);
static bool s31_xip_window_ready;

struct s31_xip_map_context {
	unsigned long pfn;
	unsigned int mapped;
	pgprot_t protection;
};

static int s31_xip_install_pte(pte_t *pte, unsigned long addr, void *data)
{
	struct s31_xip_map_context *ctx = data;

	if (WARN_ON_ONCE(!pte_none(ptep_get(pte))))
		return -EBUSY;
	set_pte_at(&init_mm, addr, pte,
		   pfn_pte(ctx->pfn++, ctx->protection));
	ctx->mapped++;
	return 0;
}

static int s31_xip_clear_pte(pte_t *pte, unsigned long addr, void *data)
{
	ptep_get_and_clear(&init_mm, addr, pte);
	return 0;
}

static bool s31_xip_virtual_valid(unsigned long addr, size_t size)
{
	return size && IS_ALIGNED(addr, PAGE_SIZE) &&
	       IS_ALIGNED(size, PAGE_SIZE) && addr >= S31_XIP_MAP_BASE &&
	       addr < S31_XIP_MAP_BASE + S31_XIP_MAP_SIZE &&
	       size <= S31_XIP_MAP_BASE + S31_XIP_MAP_SIZE - addr;
}

int esp32s31_radio_xip_map(unsigned long addr, u32 flash_offset, size_t size,
			  bool executable)
{
	struct s31_xip_map_context ctx = {
		.protection = executable ? PAGE_KERNEL_READ_EXEC : PAGE_KERNEL_READ,
	};
	unsigned int first, pages;
	int ret;

	if (!s31_xip_virtual_valid(addr, size) ||
	    !IS_ALIGNED(flash_offset, PAGE_SIZE) ||
	    !s31_xip_range(flash_offset, size, S31_XIP_FLASH_MAP_SIZE))
		return -EINVAL;
	first = (addr - S31_XIP_MAP_BASE) >> PAGE_SHIFT;
	pages = size >> PAGE_SHIFT;
	ctx.pfn = (S31_XIP_MAP_PHYS + flash_offset) >> PAGE_SHIFT;

	mutex_lock(&s31_xip_mappings_lock);
	if (!s31_xip_window_ready) {
		ret = -ENODEV;
		goto out;
	}
	if (find_next_bit(s31_xip_mappings, first + pages, first) < first + pages) {
		ret = -EBUSY;
		goto out;
	}
	ret = apply_to_page_range(&init_mm, addr, size, s31_xip_install_pte, &ctx);
	if (ret) {
		if (ctx.mapped) {
			size = (unsigned long)ctx.mapped << PAGE_SHIFT;
			apply_to_existing_page_range(&init_mm, addr, size,
						     s31_xip_clear_pte, NULL);
			flush_tlb_kernel_range(addr, addr + size);
		}
		goto out;
	}
	bitmap_set(s31_xip_mappings, first, pages);
	flush_tlb_kernel_range(addr, addr + size);
	if (executable)
		flush_icache_range(addr, addr + size);
out:
	mutex_unlock(&s31_xip_mappings_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_xip_map);

void esp32s31_radio_xip_unmap(unsigned long addr, size_t size)
{
	unsigned int first, pages;

	if (WARN_ON_ONCE(!s31_xip_virtual_valid(addr, size)))
		return;
	first = (addr - S31_XIP_MAP_BASE) >> PAGE_SHIFT;
	pages = size >> PAGE_SHIFT;

	/* The firmware owner must join every consumer before retiring pages. */
	mutex_lock(&s31_xip_mappings_lock);
	if (WARN_ON_ONCE(find_next_zero_bit(s31_xip_mappings, first + pages,
					  first) < first + pages))
		goto out;
	apply_to_existing_page_range(&init_mm, addr, size, s31_xip_clear_pte, NULL);
	flush_tlb_kernel_range(addr, addr + size);
	bitmap_clear(s31_xip_mappings, first, pages);
out:
	mutex_unlock(&s31_xip_mappings_lock);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_xip_unmap);

void *esp32s31_radio_wifi_iram_get(void)
{
	return esp32s31_radio_wifi_iram_mapping;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_wifi_iram_get);

static int __init esp32s31_radio_xip_init(void)
{
	struct vm_struct *area;
	pgd_t *pgdp;
	int ret;

	BUILD_BUG_ON(S31_XIP_MAP_BASE < VMALLOC_START ||
		     S31_XIP_MAP_BASE + S31_XIP_MAP_SIZE >= VMALLOC_END ||
		     S31_XIP_MAP_SIZE != PGDIR_SIZE ||
		     (S31_XIP_MAP_BASE & (PGDIR_SIZE - 1)));
	area = __get_vm_area_caller(S31_XIP_MAP_SIZE, VM_IOREMAP,
		S31_XIP_MAP_BASE, S31_XIP_MAP_BASE + S31_XIP_MAP_SIZE + PAGE_SIZE,
		__builtin_return_address(0));
	if (!area) {
		pr_err("esp32s31-radio: cannot reserve XIP virtual window\n");
		return -ENOMEM;
	}
	if ((unsigned long)area->addr != S31_XIP_MAP_BASE) {
		pr_err("esp32s31-radio: XIP window allocated at %px\n", area->addr);
		free_vm_area(area);
		return -EBUSY;
	}
	pgdp = pgd_offset_k(S31_XIP_MAP_BASE);
	/* pgd_none() is a folded-level stub on Sv32; test the real PMD. */
	if (!pmd_none(*(pmd_t *)pgdp)) {
		pr_err("esp32s31-radio: XIP PGD already populated: %lx\n", pgd_val(*pgdp));
		free_vm_area(area);
		return -EBUSY;
	}
	/* Reserve a single permanent Sv32 PTE table before any user PGDs
	 * inherit this part of init_mm. Role attachment changes only leaves;
	 * neither a retired mapping nor its guard changes the shared PGD. */
	ret = apply_to_page_range(&init_mm, S31_XIP_MAP_BASE, S31_XIP_MAP_SIZE,
				  NULL, NULL);
	if (ret) {
		free_vm_area(area);
		return ret;
	}
	/* The Wi-Fi-specific IDF IRAM sections execute from the unused upper
	 * part of the private SRAM heap. A high alias keeps PC-relative calls
	 * near radio XIP. Both this alias and the supervisor physical radio
	 * windows remain reachable across user process page-table switches.
	 * Leave a gap for the XIP vmalloc area's guard page.  VM_IOREMAP
	 * aligns this 72 KiB request to 128 KiB, so the alias must be aligned
	 * to that boundary as well. */
	BUILD_BUG_ON(S31_XIP_WIFI_IRAM_BASE <
		     S31_XIP_MAP_BASE + S31_XIP_MAP_SIZE + PAGE_SIZE ||
		     (S31_XIP_WIFI_IRAM_BASE & 0x1ffffU) ||
		     S31_XIP_WIFI_IRAM_BASE + S31_XIP_WIFI_IRAM_MAP_SIZE +
						 PAGE_SIZE >= VMALLOC_END ||
		     S31_XIP_WIFI_IRAM_MAP_SIZE != PAGE_ALIGN(
						 S31_XIP_WIFI_IRAM_CAPACITY));
	area = __get_vm_area_caller(S31_XIP_WIFI_IRAM_MAP_SIZE, VM_IOREMAP,
		S31_XIP_WIFI_IRAM_BASE,
		S31_XIP_WIFI_IRAM_BASE + S31_XIP_WIFI_IRAM_MAP_SIZE + PAGE_SIZE,
		__builtin_return_address(0));
	if (!area || (unsigned long)area->addr != S31_XIP_WIFI_IRAM_BASE) {
		pr_err("esp32s31-radio: cannot reserve Wi-Fi IRAM alias\n");
		if (area)
			free_vm_area(area);
		return -ENOMEM;
	}
	area->phys_addr = S31_XIP_WIFI_IRAM_PHYS;
	ret = ioremap_page_range(S31_XIP_WIFI_IRAM_BASE,
		S31_XIP_WIFI_IRAM_BASE + S31_XIP_WIFI_IRAM_MAP_SIZE,
		S31_XIP_WIFI_IRAM_PHYS, PAGE_KERNEL);
	if (!ret)
		ret = set_memory_x(S31_XIP_WIFI_IRAM_BASE,
				   S31_XIP_WIFI_IRAM_MAP_SIZE >> PAGE_SHIFT);
	if (ret) {
		pr_err("esp32s31-radio: Wi-Fi IRAM mapping failed: %d\n", ret);
		vunmap_range(S31_XIP_WIFI_IRAM_BASE,
			     S31_XIP_WIFI_IRAM_BASE + S31_XIP_WIFI_IRAM_MAP_SIZE);
		free_vm_area(area);
		return ret;
	}
	flush_tlb_kernel_range(S31_XIP_WIFI_IRAM_BASE,
		S31_XIP_WIFI_IRAM_BASE + S31_XIP_WIFI_IRAM_MAP_SIZE);
	esp32s31_radio_wifi_iram_mapping = area->addr;

	/* Map kernel hot Wi-Fi/radio SRAM code (copied in __copy_data) ROX. */
	if (IS_ENABLED(CONFIG_ESP32S31_HOT_SRAM)) {
		area = __get_vm_area_caller(S31_HOT_SRAM_SIZE, VM_IOREMAP,
			S31_HOT_SRAM_BASE,
			S31_HOT_SRAM_BASE + S31_HOT_SRAM_SIZE + PAGE_SIZE,
			__builtin_return_address(0));
		if (!area || (unsigned long)area->addr != S31_HOT_SRAM_BASE) {
			pr_err("esp32s31-radio: cannot reserve hot SRAM alias\n");
			if (area)
				free_vm_area(area);
			return -ENOMEM;
		}
		area->phys_addr = S31_HOT_SRAM_PHYS;
		ret = ioremap_page_range(S31_HOT_SRAM_BASE,
			S31_HOT_SRAM_BASE + S31_HOT_SRAM_SIZE,
			S31_HOT_SRAM_PHYS, PAGE_KERNEL);
		if (!ret)
			ret = set_memory_ro(S31_HOT_SRAM_BASE,
					    S31_HOT_SRAM_SIZE >> PAGE_SHIFT);
		if (!ret)
			ret = set_memory_x(S31_HOT_SRAM_BASE,
					   S31_HOT_SRAM_SIZE >> PAGE_SHIFT);
		if (ret) {
			pr_err("esp32s31-radio: hot SRAM mapping failed: %d\n", ret);
			vunmap_range(S31_HOT_SRAM_BASE,
				     S31_HOT_SRAM_BASE + S31_HOT_SRAM_SIZE);
			free_vm_area(area);
			return ret;
		}
		flush_tlb_kernel_range(S31_HOT_SRAM_BASE,
			S31_HOT_SRAM_BASE + S31_HOT_SRAM_SIZE);
		flush_icache_all();
	}

	s31_xip_window_ready = true;
	return 0;
}
postcore_initcall(esp32s31_radio_xip_init);
#endif
