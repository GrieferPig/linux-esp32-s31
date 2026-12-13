/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_ESPRESSIF_ESP32P4_H
#define _LINUX_SOC_ESPRESSIF_ESP32P4_H
#include <linux/types.h>

#define ESP32P4_RAM_START 0x48000000U
#define ESP32P4_RAM_END   0x49000000U
#define ESP32P4_CACHE_CHUNK 0x4000U

extern u32 esp32p4_clic_rev1;
void esp32p4_cache_sync_for_exec(unsigned long start, unsigned long end);
void esp32p4_cache_sync_all_for_exec(void);
int esp32p4_display_cache_writeback(u32 start, u32 size);
int esp32p4_vm_cache_wb_inval(u32 start, u32 size);
int esp32p4_vm_cache_wb_inval_remap(u32 start, u32 size);
int esp32p4_vm_cache_wb_inval_scratch(u32 start, u32 size);
int esp32p4_vm_cache_invalidate_scratch(u32 start, u32 size);
int esp32p4_vm_cache_invalidate(u32 start, u32 size);
int esp32p4_vm_cache_invalidate_remap(u32 start, u32 size);
int esp32p4_vm_cache_sync_exec(u32 start, u32 size, bool wb_data);
int esp32p4_flash_cache_invalidate(u32 start, u32 size);
#endif
